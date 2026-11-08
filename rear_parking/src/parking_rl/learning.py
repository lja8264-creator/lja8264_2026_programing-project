"""SB3 PPO training, immutable evaluation manifests, checkpoint bundles."""
import copy
import csv
import hashlib
import importlib.metadata
import json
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
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
from .env import ParkingEnv
from .providers import observation_contract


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
    return result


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


def evaluate(model, config, cases, norm=None, stage_limit=5, source='truth', record=None, render=False, deterministic=True):
    """Independent explicit starts; frozen policy, with a declared inference mode."""
    c=copy.deepcopy(config);c['perception']['source']=source
    env=ParkingEnv(c,render_mode='human' if render else None);rows=[]
    if model is not None:model.policy.set_training_mode(False)
    rng=torch.get_rng_state()
    cuda_rng=torch.cuda.get_rng_state_all() if torch.cuda.is_initialized() else None
    try:
        for case in cases:
            if case['stage']>stage_limit:continue
            if not deterministic:torch.manual_seed(case['seed']+30000)
            obs,info=env.reset(seed=case['seed'],options=case['options']|{'stage':case['stage']})
            total=0.;trajectory=[]
            for _ in range(int(np.ceil(c['simulation']['horizon']/c['simulation']['dt']))+2):
                if model is None:action=np.zeros(2,np.float32)
                else:
                    normalized=norm.normalize_obs(obs.copy()) if norm is not None else obs
                    action,_=model.predict(normalized,deterministic=deterministic)
                obs,reward,term,trunc,info=env.step(action);total+=reward
                trajectory.append(dict(action=np.asarray(action).tolist(),state=info['state'],
                                       time=info['elapsed'],reward=reward,terms=info['reward_terms']))
                if term or trunc:break
            rows.append(dict(case=case['name'],stage=case['stage'],seed=case['seed'],
                             target_id=info['target_id'],parking_style=info['parking_style'],region_id=info['region_id'],
                             reward=total,**{k:info[k] for k in ('reason','position_error','angle_error','elapsed','gear_switches',
                                                               'line_contact_seconds','line_crossings','center_error_m',
                                                               'left_clearance_m','right_clearance_m','center_quality')}))
            if record is not None:
                write_json(Path(record)/f"{case['name']}.json",dict(format=1,config=c,seed=case['seed'],policy_mode='deterministic' if deterministic else 'stochastic',
                           options=case['options']|{'stage':case['stage']},initial=env.initial_state,steps=trajectory))
    finally:
        env.close();torch.set_rng_state(rng)
        if cuda_rng is not None:torch.cuda.set_rng_state_all(cuda_rng)
    summaries={}
    for stage in sorted({r['stage'] for r in rows}):
        summaries[str(stage)]=summarize([r for r in rows if r['stage']==stage])
    return dict(source=source,horizon_seconds=c['simulation']['horizon'],policy_mode='deterministic' if deterministic else 'stochastic',
                aggregate=summarize(rows),stages=summaries,episodes=rows,
                styles={style:summarize([r for r in rows if r['parking_style']==style]) for style in sorted({r['parking_style'] for r in rows})},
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
                **{f'mean_{key}':float(np.mean([r[key] for r in rows])) for key in
                   ('position_error','angle_error','elapsed','gear_switches')})


class TimedPPO(PPO):
    def train(self):
        begin=time.perf_counter()
        super().train()
        self.update_seconds=getattr(self,'update_seconds',[])+[time.perf_counter()-begin]


class ExperimentCallback(BaseCallback):
    def __init__(self, config, output, cases):
        super().__init__();self.c=config;self.output=Path(output);self.cases=cases
        self.evaluations=[];self.good=0;self.eval_seconds=0.;self.peak_rss=0
        self.last_eval=0;self.last_checkpoint=0
        self.reward_file=(self.output/'reward_terms.csv').open('w',newline='')
        self.reward_writer=csv.DictWriter(self.reward_file,fieldnames=['step','position','angle','time','steering',
                   'gear','success','collision','out_of_bounds','line_contact','line_entry','center_progress','centered_success',
                   'center_error_m','left_clearance_m','right_clearance_m','reason','actual_speed','actual_steer','actual_gear',
                   'actual_x','actual_y','actual_yaw','elapsed','gear_switches','line_contact_seconds','line_crossings','line_hit_ids',
                   'action_steer','action_speed','target_valid','safety_stop','start_kind','target_id','parking_style','region_id'])
        self.reward_writer.writeheader()
        self.start_file=(self.output/'start_states.jsonl').open('w')

    def _on_training_start(self):
        self.last_eval=self.model.num_timesteps;self.last_checkpoint=self.model.num_timesteps

    def close_logs(self):
        if not self.reward_file.closed:self.reward_file.close()
        if not self.start_file.closed:self.start_file.close()

    def _on_training_end(self):self.close_logs()

    def _on_step(self):
        cfg=self.c['training'];self.peak_rss=max(self.peak_rss,psutil.Process().memory_info().rss)
        for info,action in zip(self.locals['infos'],self.locals['clipped_actions']):
            terms=info['reward_terms'];state=info['state']
            self.reward_writer.writerow(dict(step=self.num_timesteps,**terms,reason=info['reason'],
                    actual_speed=state['speed'],actual_steer=state['steer'],actual_gear=state['gear'],
                    actual_x=state['x'],actual_y=state['y'],actual_yaw=state['yaw'],
                    **{key:info[key] for key in ('elapsed','gear_switches','line_contact_seconds','line_crossings')},
                    line_hit_ids=json.dumps(info['line_hit_ids']),
                    action_steer=float(action[0]),action_speed=float(action[1]),
                    **{key:info[key] for key in ('center_error_m','left_clearance_m','right_clearance_m')},
                    target_valid=info['target_valid'],safety_stop=info['safety_stop'],
                    start_kind=info['start_kind'],target_id=info['target_id'],parking_style=info['parking_style'],region_id=info['region_id']))
            if info['episode_step']==1:
                self.start_file.write(json.dumps(dict(step=self.num_timesteps,start_kind=info['start_kind'],
                                      target_id=info['target_id'],state=info['initial_state'],goal=info['goal'],
                                      parking_style=info['parking_style'],region_id=info['region_id']))+'\n')
                self.start_file.flush()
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
            result=evaluate(self.model,self.c,selected,norm,stage_limit=stage,source=source,deterministic=deterministic)
            if source!='truth':result['truth_reference']=evaluate(self.model,self.c,selected,norm,stage_limit=stage,source='truth',deterministic=deterministic)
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


def train(config, output, steps, validation, resume=None):
    output=Path(output)
    if output.exists() and any(output.iterdir()):raise ValueError('Output directory must be new; use a new directory with --resume')
    output.mkdir(parents=True,exist_ok=True)
    c=copy.deepcopy(config);cfg=c['training'];torch.set_num_threads(cfg['threads'])
    base=DummyVecEnv([lambda:Monitor(ParkingEnv(c),str(output/'episodes.csv'))]);base.seed(cfg['seed'])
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
                           **{key:cfg[key] for key in ('target_kl',) if key in cfg})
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
                      policy_kwargs=dict(net_arch=cfg['net_arch'],activation_fn={'tanh':torch.nn.Tanh,'relu':torch.nn.ReLU}[cfg.get('activation','tanh')]),verbose=0)
    model.set_logger(configure(str(output),['csv','tensorboard']))
    model.update_seconds=[]  # instrument this invocation, excluding loaded history
    save_bundle(model,c,output/'initial',norm)
    if json.loads(Path(validation).read_text())['split']!='validation':raise ValueError('Curriculum requires validation split, not the final held_out test')
    callback=ExperimentCallback(c,output,fixed_cases(validation));start_steps=model.num_timesteps
    begin=time.perf_counter()
    try:
        model.learn(total_timesteps=steps,reset_num_timesteps=not bool(resume),callback=callback)
        elapsed=time.perf_counter()-begin
        save_bundle(model,c,output/'final',norm)
        updates=getattr(model,'update_seconds',[])
        report=dict(wall_seconds=elapsed,requested_steps=steps,environment_steps=model.num_timesteps-start_steps,
                    initial_timesteps=start_steps,final_timesteps=model.num_timesteps,
                    steps_per_second=(model.num_timesteps-start_steps)/elapsed,update_seconds=updates,
                    total_update_seconds=sum(updates),validation_seconds=callback.eval_seconds,
                    peak_sampled_rss_mb=callback.peak_rss/1024**2,device=str(model.device),
                    final_stage=base.get_attr('stage')[0],evaluations=callback.evaluations,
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
