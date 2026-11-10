"""SB3 PPO training, immutable evaluation manifests, checkpoint bundles."""
import copy
import csv
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import time
import numpy as np
import psutil
import torch
import yaml
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize,SubprocVecEnv,VecMonitor
from .env import ParkingEnv
from .providers import observation_contract
from .action_codec import encoding,decode,encode


def write_json(path, value):
    Path(path).parent.mkdir(parents=True,exist_ok=True)
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def fingerprint(config):
    schema,names=observation_contract(config)
    result=dict(schema=schema,names=names,max_speed=config['vehicle']['max_speed'],
                max_steer=config['vehicle']['max_steer'],rays=16)
    if config.get('observation',{}).get('paint_rays',False) or config.get('observation',{}).get('control_history',False):result['decision_dt']=config['simulation']['dt']
    if config.get('observation',{}).get('control_history',False):result['history_stop_speed']=config['vehicle']['gear_stop_speed']
    if 'speed_deadband_mps' in config['vehicle']:result['speed_deadband_mps']=config['vehicle']['speed_deadband_mps']
    if 'command_speed_cap_mps' in config['simulation']:result['command_speed_cap_mps']=config['simulation']['command_speed_cap_mps']
    for key in ('parking_speed_cap_mps','parking_slowdown_distance_m','parking_speed_transition_m'):
        if key in config['simulation']:result[key]=config['simulation'][key]
    if 'action_speed_scale' in config['simulation']:result['action_speed_scale']=config['simulation']['action_speed_scale']
    if encoding(config):result['action_encoding']=encoding(config)
    return result


def demonstration_weights(raw,actions,config):
    """Emphasize rare steering release, braking and final-stop decisions."""
    names=observation_contract(config)[1];actions=decode(config,actions)
    weights=np.where(np.abs(actions[:,1])<.05,2.,1.)
    distance=np.linalg.norm(raw[:,:2]*12.,axis=1)
    weights*=np.where(distance<.4,4.,1.)
    if 'last_target_steer/max' in names:
        sim=config['simulation'];cap=sim.get('command_speed_cap_mps',config['vehicle']['max_speed'])
        if 'parking_speed_cap_mps' in sim:
            fraction=np.clip((distance-sim['parking_slowdown_distance_m'])/sim['parking_speed_transition_m'],0.,1.)
            cap=sim['parking_speed_cap_mps']+(cap-sim['parking_speed_cap_mps'])*fraction
        speed_scale=cap if sim.get('action_speed_scale')=='command_cap' else config['vehicle']['max_speed']
        previous_speed=raw[:,names.index('last_target_speed/max')]*config['vehicle']['max_speed']
        changed=(np.abs(actions[:,0]-raw[:,names.index('last_target_steer/max')])>.15)
        changed|=np.abs(actions[:,1]*speed_scale-previous_speed)>.08
        weights*=np.where(changed,10.,1.)
    return weights.astype(np.float32)


def save_bundle(model, config, directory, norm=None):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    model.save(directory/'model.zip')
    if norm is not None:norm.save(directory/'vecnormalize.pkl')
    (directory/'config.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    versions={p:importlib.metadata.version(p) for p in ('torch','numpy','gymnasium','stable-baselines3','pygame')}
    write_json(directory/'metadata.json',dict(format=1,preprocessing=fingerprint(config),
               timesteps=model.num_timesteps,versions=versions,python=platform.python_version(),
               model_sha256=hashlib.sha256((directory/'model.zip').read_bytes()).hexdigest(),
               normalization=norm is not None,seed=config['training']['seed'],
               source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')}))


def load_policy(directory, config, device='cpu'):
    torch.set_num_threads(config['training']['threads'])
    directory=Path(directory);meta=json.loads((directory/'metadata.json').read_text())
    if meta['preprocessing']!=fingerprint(config):raise ValueError('Observation schema/scales changed: retraining required')
    if hashlib.sha256((directory/'model.zip').read_bytes()).hexdigest()!=meta['model_sha256']:
        raise ValueError('Model/checkpoint hash mismatch')
    model=PPO.load(directory/'model.zip',device=device);model.policy.set_training_mode(False)
    norm=None
    if meta['normalization']:
        norm=VecNormalize.load(directory/'vecnormalize.pkl',DummyVecEnv([lambda:ParkingEnv(config)]))
        norm.training=False;norm.norm_reward=False
    return model,norm


def fixed_cases(path):
    data=json.loads(Path(path).read_text())
    if data.get('split') not in ('held_out','validation'):raise ValueError('Expected separate validation/held_out manifest')
    return data['cases']


def evaluate(model, config, cases, norm=None, stage_limit=5, source='truth', record=None, render=False, deterministic=True,env_factory=ParkingEnv):
    """Independent explicit starts; frozen policy, with a declared inference mode."""
    c=copy.deepcopy(config);c['perception']['source']=source
    env=env_factory(c,render_mode='human' if render else None);rows=[]
    if model is not None:model.policy.set_training_mode(False)
    rng=torch.get_rng_state()
    cuda_rng=torch.cuda.get_rng_state_all() if torch.cuda.is_initialized() else None
    try:
        for case in cases:
            if case['stage']>stage_limit:continue
            if not deterministic:torch.manual_seed(case['seed']+30000)
            obs,info=env.reset(seed=case['seed'],options=case['options']|{'stage':case['stage']})
            total=0.;trajectory=[];steering_limits=0
            for step_index in range(int(np.ceil(c['simulation']['horizon']/c['simulation']['dt']))+2):
                if model is not None and not deterministic and model.use_sde and step_index%max(1,model.sde_sample_freq)==0:
                    model.policy.reset_noise()
                if model is None:action=encode(c,np.zeros(2,np.float32))
                else:
                    normalized=norm.normalize_obs(obs.copy()) if norm is not None else obs
                    action,_=model.predict(normalized,deterministic=deterministic)
                steering_limits+=int(abs(float(decode(config,action)[0]))>=.95)
                obs,reward,term,trunc,info=env.step(action);total+=reward
                trajectory.append(dict(action=np.asarray(action).tolist(),state=info['state'],
                                       time=info['elapsed'],reward=reward,terms=info['reward_terms']))
                if term or trunc:break
            rows.append(dict(case=case['name'],stage=case['stage'],seed=case['seed'],
                             target_id=info['target_id'],parking_style=info['parking_style'],region_id=info['region_id'],
                             reward=total,steering_limit_fraction=steering_limits/len(trajectory),**{k:info[k] for k in ('reason','position_error','angle_error','elapsed','gear_switches',
                                                               'line_contact_seconds','line_crossings','center_error_m',
                                                               'left_clearance_m','right_clearance_m','center_quality')}))
            if record is not None:
                write_json(Path(record)/f"{case['name']}.json",dict(format=1,config=c,seed=case['seed'],policy_mode='deterministic' if deterministic else 'stochastic',
                           options=case['options']|{'stage':case['stage']},initial=env.initial_state,steps=trajectory))
    finally:
        env.close();torch.set_rng_state(rng)
        if cuda_rng is not None:torch.cuda.set_rng_state_all(cuda_rng)
    return evaluation_result(rows,c,deterministic,source)


def evaluation_result(rows,config,deterministic=True,source='truth'):
    summaries={}
    for stage in sorted({r['stage'] for r in rows}):
        summaries[str(stage)]=summarize([r for r in rows if r['stage']==stage])
    return dict(source=source,horizon_seconds=config['simulation']['horizon'],policy_mode='deterministic' if deterministic else 'stochastic',
                aggregate=summarize(rows),stages=summaries,episodes=rows,
                styles={style:summarize([r for r in rows if r['parking_style']==style]) for style in sorted({r['parking_style'] for r in rows})},
                targets={target:summarize([r for r in rows if r['target_id']==target]) for target in sorted({r['target_id'] for r in rows})},
                regions={region:summarize([r for r in rows if r['region_id']==region]) for region in sorted({r['region_id'] for r in rows})})


def summarize(rows):
    n=len(rows)
    if not n:return {'attempts':0}
    successful=[r for r in rows if r['reason']=='success']
    center_errors=[r['center_error_m'] for r in rows if r.get('center_error_m') is not None]
    success_center_errors=[r['center_error_m'] for r in successful if r.get('center_error_m') is not None]
    return dict(attempts=n,success_rate=len(successful)/n,
                clean_success_rate=sum(r['reason']=='success' and r.get('line_crossings',0)==0 for r in rows)/n,
                mean_center_error_m=float(np.mean(center_errors)) if center_errors else None,
                mean_success_center_error_m=float(np.mean(success_center_errors)) if success_center_errors else None,
                collision_rate=sum(r['reason']=='collision' for r in rows)/n,
                timeout_rate=sum(r['reason']=='timeout' for r in rows)/n,
                out_of_bounds_rate=sum(r['reason']=='out_of_bounds' for r in rows)/n,
                line_violation_rate=sum(r.get('line_crossings',0)>0 for r in rows)/n,
                mean_line_contact_seconds=float(np.mean([r.get('line_contact_seconds',0.) for r in rows])),
                mean_line_crossings=float(np.mean([r.get('line_crossings',0) for r in rows])),
                mean_success_parking_time_s=float(np.mean([r['elapsed'] for r in successful])) if successful else None,
                **({'mean_steering_limit_fraction':float(np.mean([r['steering_limit_fraction'] for r in rows]))} if all('steering_limit_fraction' in r for r in rows) else {}),
                **{f'mean_{key}':float(np.mean([r[key] for r in rows])) for key in
                   ('position_error','angle_error','elapsed','gear_switches')})


class TimedPPO(PPO):
    def _excluded_save_params(self):
        return super()._excluded_save_params()+['_anchor_x','_anchor_y','_anchor_weights','_anchor_settings']

    def configure_demonstration_anchor(self,config,norm):
        settings=config['training'].get('demonstration_anchor')
        self._anchor_settings=settings
        self._anchor_updates=0
        self._anchor_loss=None
        self._exploration_bounds=config['training'].get('exploration_std_bounds')
        self._categorical_actions=bool(encoding(config))
        if not settings:return
        directory=Path(settings['dataset']);path=directory/'train.npz'
        if hashlib.sha256(path.read_bytes()).hexdigest()!=settings['sha256']:
            raise ValueError('Demonstration anchor hash mismatch')
        description=json.loads((directory/'dataset.json').read_text())
        if description['preprocessing']!=fingerprint(config):raise ValueError('Demonstration anchor schema differs')
        if not config['training'].get('freeze_obs_normalization',False):
            raise ValueError('Demonstration anchor requires frozen training-only normalization')
        with np.load(path) as data:
            raw=data['observations'];actions=data['actions']
            weights=demonstration_weights(raw,actions,config)
            self._anchor_x=torch.as_tensor(norm.normalize_obs(raw) if norm is not None else raw,device=self.device)
            self._anchor_y=torch.as_tensor(actions,device=self.device)
            self._anchor_weights=torch.as_tensor(weights,dtype=torch.float32,device=self.device)

    def train(self):
        begin=time.perf_counter()
        super().train()
        settings=getattr(self,'_anchor_settings',None)
        if settings:
            parameters=list(self.policy.mlp_extractor.policy_net.parameters())+list(self.policy.action_net.parameters())
            for _ in range(settings['steps']):
                indices=torch.randint(len(self._anchor_x),(settings['batch_size'],),device=self.device)
                distribution=self.policy.get_distribution(self._anchor_x[indices])
                action_weights=torch.as_tensor(settings.get('action_weights',[1.,4.]),device=self.device)
                if self._categorical_actions:
                    errors=torch.stack([-head.log_prob(self._anchor_y[indices,i].long())
                        for i,head in enumerate(distribution.distribution)],dim=1)
                    mse=(errors*action_weights).mean(1)
                else:
                    prediction=distribution.get_actions(deterministic=True)
                    mse=((prediction-self._anchor_y[indices]).square()*action_weights).mean(1)
                loss=settings['coefficient']*(mse*self._anchor_weights[indices]).mean()
                self.policy.optimizer.zero_grad();loss.backward()
                torch.nn.utils.clip_grad_norm_(parameters,self.max_grad_norm)
                self.policy.optimizer.step()
                self._anchor_updates+=1
            self._anchor_loss=float(loss.detach())
            self.logger.record('train/demonstration_anchor_loss',float(loss.detach()))
            if self.use_sde and self._exploration_bounds:
                with torch.no_grad():
                    latent=self.policy.mlp_extractor.forward_actor(self.policy.extract_features(self._anchor_x[:2048]))
                    rms=max(1e-3,float(torch.sqrt(latent.square().sum(1).mean())))
                    low,high=self._exploration_bounds
                    self.policy.log_std.clamp_(math.log(low/rms),math.log(high/rms))
        self.update_seconds=getattr(self,'update_seconds',[])+[time.perf_counter()-begin]


class ExperimentCallback(BaseCallback):
    def __init__(self, config, output, cases, env_factory=ParkingEnv):
        super().__init__();self.c=config;self.output=Path(output);self.cases=cases
        self.env_factory=env_factory
        self.evaluations=[];self.good=0;self.eval_seconds=0.;self.peak_rss=0
        self.last_eval=0;self.last_checkpoint=0
        self.worker_count=int(config['training'].get('num_envs',1))
        self.worker_steps=[0]*self.worker_count
        self.reward_files=[];self.reward_writers=[];self.start_files=[]
        fields=(['step','position','angle','time','steering',
                   'gear','success','collision','out_of_bounds','line_contact','line_entry','center_progress','centered_success',
                   'center_error_m','left_clearance_m','right_clearance_m','reason','actual_speed','actual_steer','actual_gear',
                   'actual_x','actual_y','actual_yaw','elapsed','gear_switches','line_contact_seconds','line_crossings','line_hit_ids',
                   'action_steer','action_speed','command_steer','command_speed','target_valid','safety_stop','start_kind','target_id','parking_style','region_id']+
                   (['entry_progress','entry_violation','entry_complete','entry_progress_m','maneuver_phase'] if self.c['simulation'].get('forward_entry') else []))
        if self.worker_count>1:fields+=['global_step','env_id']
        for worker in range(self.worker_count):
            directory=self.output if worker==0 else self.output/'workers'/f'env_{worker:03d}'
            directory.mkdir(parents=True,exist_ok=True)
            stream=(directory/'reward_terms.csv').open('w',newline='')
            writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
            self.reward_files.append(stream);self.reward_writers.append(writer)
            self.start_files.append((directory/'start_states.jsonl').open('w'))
        self.reward_file=self.reward_files[0];self.start_file=self.start_files[0]

    def _on_training_start(self):
        self.last_eval=self.model.num_timesteps;self.last_checkpoint=self.model.num_timesteps
        self.worker_steps=[self.model.num_timesteps]*self.worker_count

    def close_logs(self):
        for stream in self.reward_files+self.start_files:
            if not stream.closed:stream.close()

    def _on_training_end(self):self.close_logs()

    def _on_step(self):
        cfg=self.c['training'];self.peak_rss=max(self.peak_rss,psutil.Process().memory_info().rss)
        for worker,(info,action) in enumerate(zip(self.locals['infos'],self.locals['clipped_actions'])):
            self.worker_steps[worker]+=1
            step=self.worker_steps[worker]
            clock=dict(global_step=self.num_timesteps-self.worker_count+worker+1,env_id=worker) if self.worker_count>1 else {}
            self.logger.record_mean('diagnostics/steering_limit_fraction',float(abs(decode(self.c,action)[0])>=.95))
            terms=info['reward_terms'];state=info['state']
            entry={key:info[key] for key in ('entry_complete','entry_progress_m','maneuver_phase')} if self.c['simulation'].get('forward_entry') else {}
            self.reward_writers[worker].writerow(dict(step=step,**clock,**terms,reason=info['reason'],
                    actual_speed=state['speed'],actual_steer=state['steer'],actual_gear=state['gear'],
                    actual_x=state['x'],actual_y=state['y'],actual_yaw=state['yaw'],
                    **{key:info[key] for key in ('elapsed','gear_switches','line_contact_seconds','line_crossings')},
                    line_hit_ids=json.dumps(info['line_hit_ids']),
                    action_steer=float(action[0]),action_speed=float(action[1]),
                    command_steer=float(decode(self.c,action)[0]),command_speed=float(decode(self.c,action)[1]),
                    **{key:info[key] for key in ('center_error_m','left_clearance_m','right_clearance_m')},
                    target_valid=info['target_valid'],safety_stop=info['safety_stop'],
                    start_kind=info['start_kind'],target_id=info['target_id'],parking_style=info['parking_style'],region_id=info['region_id'],**entry))
            if info['episode_step']==1:
                self.start_files[worker].write(json.dumps(dict(step=step,**clock,start_kind=info['start_kind'],
                                      target_id=info['target_id'],state=info['initial_state'],goal=info['goal'],
                                      parking_style=info['parking_style'],region_id=info['region_id']))+'\n')
                self.start_files[worker].flush()
            for name,value in terms.items():self.logger.record_mean('reward/'+name,value)
        stop_file=cfg.get('stop_file')
        if stop_file and Path(stop_file).exists():
            self.stop_reason='stop_requested';return False
        norm=self.model.get_vec_normalize_env()
        if self.num_timesteps-self.last_checkpoint>=cfg['checkpoint_every']:
            save_bundle(self.model,self.c,self.output/f'checkpoint_{self.num_timesteps}',norm)
            self.last_checkpoint=self.num_timesteps
        if self.num_timesteps-self.last_eval>=cfg['eval_every']:
            begin=time.perf_counter();stage=self.training_env.get_attr('stage')[0]
            # A validation manifest drives curriculum. Final test uses a separate file.
            selected=[]
            for level in range(1,stage+1):selected.extend([r for r in self.cases if r['stage']==level][:cfg['eval_episodes']])
            source=self.c['perception']['source']
            deterministic=cfg.get('eval_deterministic',True)
            result=evaluate(self.model,self.c,selected,norm,stage_limit=stage,source=source,deterministic=deterministic,env_factory=self.env_factory)
            if source!='truth':result['truth_reference']=evaluate(self.model,self.c,selected,norm,stage_limit=stage,source='truth',deterministic=deterministic,env_factory=self.env_factory)
            self.model.policy.set_training_mode(True)
            result.update(timesteps=self.num_timesteps,stage=stage)
            self.evaluations.append(result);write_json(self.output/'validation.json',self.evaluations)
            current=result['stages'].get(str(stage),{}).get('success_rate',0)
            retention=all(v['success_rate']>=cfg['retention_success'] for k,v in result['stages'].items() if int(k)<stage)
            if 'truth_reference' in result:
                retention=retention and all(v['success_rate']>=cfg['retention_success'] for v in result['truth_reference']['stages'].values())
            self.good=self.good+1 if current>=cfg['promotion_success'] and retention else 0
            if cfg['curriculum'] and self.good>=cfg['promotion_checks'] and stage<5:
                self.training_env.env_method('set_stage',stage+1);self.good=0
                self.c['simulation']['stage']=stage+1
            self.eval_seconds+=time.perf_counter()-begin;self.last_eval=self.num_timesteps
            self.logger.record('validation/success_rate',result['aggregate']['success_rate'])
            for level,metrics in result['stages'].items():
                self.logger.record(f'validation_stage_{level}/success_rate',metrics['success_rate'])
                self.logger.record(f'validation_stage_{level}/position_error_m',metrics['mean_position_error'])
        return True


def create_training_env(factory,config,index,count):
    env=factory(config)
    if hasattr(env,'set_worker_index'):env.set_worker_index(index,count)
    return env


def train(config, output, steps, validation, resume=None, env_factory=None):
    output=Path(output)
    if output.exists() and any(output.iterdir()):raise ValueError('Output directory must be new; use a new directory with --resume')
    output.mkdir(parents=True,exist_ok=True)
    c=copy.deepcopy(config);cfg=c['training'];torch.set_num_threads(cfg['threads'])
    factory=env_factory or ParkingEnv
    count=int(cfg.get('num_envs',1))
    if count<1:raise ValueError('num_envs must be positive')
    if count==1:base=DummyVecEnv([lambda:Monitor(create_training_env(factory,c,0,1),str(output/'episodes.csv'))])
    else:base=VecMonitor(SubprocVecEnv([lambda index=index:create_training_env(factory,c,index,count) for index in range(count)],start_method='spawn'),filename=str(output/'episodes.csv'))
    base.seed(cfg['seed'])
    norm=None
    if resume:
        old_model,old_norm=load_policy(resume,c,cfg['device'])
        if bool(old_norm)!=bool(cfg['vec_normalize']):raise ValueError('Normalization mode differs from checkpoint')
        if old_norm is not None:
            old_norm.close();norm=VecNormalize.load(Path(resume)/'vecnormalize.pkl',base)
            norm.training=not cfg.get('freeze_obs_normalization',False)
        model=TimedPPO.load(Path(resume)/'model.zip',env=norm or base,device=cfg['device'],
                           **{key:cfg[key] for key in ('learning_rate','n_steps','batch_size','n_epochs',
                                                      'gamma','gae_lambda','ent_coef','seed')},
                           **{key:cfg[key] for key in ('target_kl','use_sde','sde_sample_freq') if key in cfg})
        del old_model
        # Restoring stronger weights must not rewind the real interaction clock.
        floor=int(cfg.get('resume_timestep_floor',0))
        if floor<0:raise ValueError('Negative resume timestep floor')
        model.num_timesteps=max(model.num_timesteps,floor)
    else:
        if cfg['vec_normalize']:norm=VecNormalize(base,norm_obs=True,norm_reward=False)
        model=TimedPPO('MlpPolicy',norm or base,device=cfg['device'],seed=cfg['seed'],
                      learning_rate=cfg['learning_rate'],n_steps=cfg['n_steps'],batch_size=cfg['batch_size'],
                      n_epochs=cfg['n_epochs'],gamma=cfg['gamma'],gae_lambda=cfg['gae_lambda'],ent_coef=cfg['ent_coef'],
                      target_kl=cfg.get('target_kl'),
                      use_sde=cfg.get('use_sde',False),sde_sample_freq=cfg.get('sde_sample_freq',-1),
                      policy_kwargs=dict(net_arch=cfg['net_arch'],activation_fn={'tanh':torch.nn.Tanh,'relu':torch.nn.ReLU}[cfg.get('activation','tanh')],
                                         **cfg.get('policy_kwargs',{})),verbose=0)
    model.configure_demonstration_anchor(c,norm)
    model.set_logger(configure(str(output),['csv','tensorboard']))
    model.update_seconds=[]  # instrument this invocation, excluding loaded history
    save_bundle(model,c,output/'initial',norm)
    if json.loads(Path(validation).read_text())['split']!='validation':raise ValueError('Curriculum requires validation split, not the final held_out test')
    callback=ExperimentCallback(c,output,fixed_cases(validation),env_factory=factory);start_steps=model.num_timesteps
    begin=time.perf_counter()
    try:
        model.learn(total_timesteps=steps,reset_num_timesteps=not bool(resume),callback=callback)
        elapsed=time.perf_counter()-begin
        save_bundle(model,c,output/'final',norm)
        updates=getattr(model,'update_seconds',[])
        report=dict(wall_seconds=elapsed,requested_steps=steps,environment_steps=model.num_timesteps-start_steps,
                    num_envs=count,total_rollout_steps=cfg['n_steps']*count,
                    displayed_env_id=0,per_env_action_steps=[step-start_steps for step in callback.worker_steps],
                    initial_timesteps=start_steps,final_timesteps=model.num_timesteps,
                    steps_per_second=(model.num_timesteps-start_steps)/elapsed,update_seconds=updates,
                    total_update_seconds=sum(updates),validation_seconds=callback.eval_seconds,
                    peak_sampled_rss_mb=callback.peak_rss/1024**2,device=str(model.device),
                    final_stage=base.get_attr('stage')[0],evaluations=callback.evaluations,
                    demonstration_anchor_updates=model._anchor_updates,
                    demonstration_anchor_loss=model._anchor_loss,
                    stop_reason=getattr(callback,'stop_reason',None))
        write_json(output/'benchmark.json',report)
        return report
    finally:
        callback.close_logs()
        (norm or base).close()


def exploration(config, samples=96):
    """Stochastic policy outputs AND physical responses to held samples."""
    torch.set_num_threads(config['training']['threads'])
    env=ParkingEnv(config);env.action_space.seed(17)
    model=PPO('MlpPolicy',env,seed=17,n_steps=32,batch_size=32,device='cpu',
              policy_kwargs=dict(net_arch=[64,64]),verbose=0)
    obs,_=env.reset(seed=17);actions=[];movements=[]
    for i in range(samples):
        action,_=model.predict(obs,deterministic=False);actions.append(action.tolist())
        obs,_=env.reset(seed=i+1000);initial=env.state.x
        for _ in range(25):
            obs,_,t,tr,_=env.step(action)
            if t or tr:break
        movements.append([env.state.x-initial,env.state.steer,env.state.gear])
    env.close();a=np.array(actions);m=np.array(movements)
    return dict(samples=samples,action_mean=a.mean(0).tolist(),action_std=a.std(0).tolist(),
                command_forward=int((a[:,1]>.1).sum()),command_reverse=int((a[:,1]<-.1).sum()),
                actual_forward=int((m[:,0]>.05).sum()),actual_reverse=int((m[:,0]<-.05).sum()),
                actual_left=int((m[:,1]>.05).sum()),actual_right=int((m[:,1]<-.05).sum()),
                held_action_seconds=25*config['simulation']['dt'],actions=actions,physical_responses=m.tolist())
