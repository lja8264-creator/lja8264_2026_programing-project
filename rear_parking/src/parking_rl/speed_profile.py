"""Explicit offline adaptation to a faster cruise and slower parking command cap."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import yaml
from .direct_ppo import latest_bundle
from .env import ParkingEnv,load_config
from .learning import fingerprint,load_policy,save_bundle,write_json


SPEED_KEYS=('command_speed_cap_mps','parking_speed_cap_mps',
            'parking_slowdown_distance_m','parking_speed_transition_m')


def adapt(source,config,output):
    """Preserve policy/statistics, explicitly version the changed action envelope."""
    source=Path(source);output=Path(output)
    if output.exists():raise ValueError('Adaptation output must be new')
    old=load_config(source/'config.yaml')
    before=copy.deepcopy(old);after=copy.deepcopy(config)
    for item in (before,after):
        item.pop('training',None)
        for key in SPEED_KEYS:item['simulation'].pop(key,None)
    if before!=after:raise ValueError('Speed adaptation may only change speed profile and training settings')
    probe=ParkingEnv(config);probe.close()
    model,norm=load_policy(source,old)
    try:
        save_bundle(model,config,output,norm)
        report=dict(source=str(source.resolve()),source_timesteps=model.num_timesteps,
            old_speed_profile={key:old['simulation'].get(key) for key in SPEED_KEYS},
            new_speed_profile={key:config['simulation'].get(key) for key in SPEED_KEYS},
            actor_critic_weights='unchanged',normalization='unchanged and frozen',
            action_normalization_max_speed_mps=config['vehicle']['max_speed'],
            training_dynamics_changed=True,old_preprocessing=fingerprint(old),
            new_preprocessing=fingerprint(config),commands_sent=False)
        write_json(output/'adaptation.json',report)
        return report
    finally:
        if norm is not None:norm.close()


def build(source,output,cruise=.5,parking=.35):
    source=latest_bundle(source);root=Path(output)
    if root.exists():raise ValueError('Preserve previous experiments: output must be new')
    c=load_config(source/'config.yaml')
    c['simulation'].update(command_speed_cap_mps=cruise,parking_speed_cap_mps=parking,
                           parking_slowdown_distance_m=6.,parking_speed_transition_m=2.)
    c['training'].update(stop_file=str(root/'STOP'),freeze_obs_normalization=True,
        resume_timestep_floor=json.loads((source/'metadata.json').read_text())['timesteps'])
    probe=ParkingEnv(c);probe.close()
    root.mkdir(parents=True)
    (root/'config.yaml').write_text(yaml.safe_dump(c,sort_keys=False))
    previous=source.parent
    # Fixed starts make before/after speed validation comparable.
    job_path=previous/'learner_job.json'
    if not job_path.exists():raise ValueError('Source run has no recorded launch configuration')
    command=json.loads(job_path.read_text())['command']
    previous_config=Path(command[command.index('--config')+1]).parent
    for name in ('validation.json','held_out.json','entrance.json'):
        shutil.copy2(previous_config/name,root/name)
    report=adapt(source,c,root/'warm_start')
    report.update(source_run=str(previous.resolve()),train_validation_starts='preserved',
        entry_rule='unchanged: D at entrance, forward to 8m gate',parking_slowdown='0.35m/s within 6m; ramp to 0.5m/s by 8m',
        previous_runs_preserved=True,live_deployment_changed=False)
    write_json(root/'provenance.json',report)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',default='rear_parking/runs/parking_forward_entry_v3')
    p.add_argument('--output',default='rear_parking/configs/ppo_forward_entry_v4_speed')
    p.add_argument('--cruise-mps',type=float,default=.5)
    p.add_argument('--parking-mps',type=float,default=.35)
    a=p.parse_args();print(json.dumps(build(a.source,a.output,a.cruise_mps,a.parking_mps),indent=2))


if __name__=='__main__':main()
