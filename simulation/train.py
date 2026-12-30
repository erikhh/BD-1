"""Train four small corrective actions with PPO, keeping the released ONNX walk frozen."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import gymnasium as gym
# Load torch before onnxruntime on Windows.
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor
from duck import Duck, ROOT, DT

torch.set_num_threads(1)


class Balance(gym.Env):
    """The reward can use simulator truth. The learned policy sees only Duck.features()."""
    def __init__(self, scene="play"):
        self.duck = Duck(scene)
        self.action_space = gym.spaces.Box(-1.,1.,(4,),dtype=np.float32)
        self.observation_space = gym.spaces.Box(-5.,5.,(11,),dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        b = self.duck
        b.reset()
        rng = self.np_random
        b.cmd[0] = rng.uniform(.08,.15)
        self.when = int(rng.integers(60,125))
        self.force = float(rng.choice([-1,1])*rng.uniform(1,7))
        self.old = np.zeros(4)
        return b.features(), {}

    def step(self, action):
        b = self.duck
        if b.tick == self.when:
            b.push(self.force)
        b.step(action)
        # Reward sustained walking near the requested speed, vertical torso and quiet corrections.
        vx = b.d.sensor("local_linvel").data[0]
        tracking = np.exp(-((vx-b.cmd[0])/.18)**2)
        reward = (.45 + .55*tracking - .4*(b.tilt/25)**2
                  - .15*min(1.,abs(b.d.qpos[1])/.20)
                  - .04*np.mean((action-self.old)**2) - .02*np.mean(action**2))
        self.old = action.copy()
        if b.fallen:
            reward -= 15
        return b.features(), float(reward), bool(b.fallen), b.tick>=300 and not b.fallen, {}


def evaluate(policy, folder):
    # Identical, previously unseen situations for each controller, including two new surfaces.
    rows = []
    for scene in ("flat","play","steps","rough"):
        env = Balance(scene)
        b = env.duck
        for test, force in enumerate([0.,-3.,3.,-5.,5.,-6.,6.]):
            for name in ("original","ppo"):
                obs,_ = env.reset(seed=2000+test)
                env.force, env.when = force, 100
                b.cmd[0] = .12
                obs = b.features()
                score = 0.
                tilts = []
                while True:
                    action = np.zeros(4) if name=="original" else policy.predict(obs,deterministic=True)[0]
                    obs,reward,fall,finished,_ = env.step(action)
                    score += reward
                    tilts.append(b.tilt)
                    if fall or finished:
                        break
                rows.append(dict(scene=scene,force_N=force,controller=name,
                                 survived=int(not fall),seconds=round(b.tick*DT,2),
                                 forward_m=round(float(b.d.qpos[0]),4),
                                 sideways_m=round(float(b.d.qpos[1]),4),
                                 peak_tilt_deg=round(max(tilts),2),reward=round(score,2)))
        for name in ("original","ppo"):
            r = [x for x in rows if x['scene']==scene and x['controller']==name]
            print(f"{scene:6} {name:9} upright {sum(x['survived'] for x in r)}/{len(r)}"
                  f"   mean progress {np.mean([x['forward_m'] for x in r]):.3f} m"
                  f"   mean return {np.mean([x['reward'] for x in r]):.1f}",flush=True)
    with (folder/"comparison.csv").open("w",newline="") as out:
        writer=csv.DictWriter(out,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps",type=int,default=16384)
    parser.add_argument("--seed",type=int,default=7)
    parser.add_argument("--scene",choices=("play","steps","rough","flat"),default="play")
    parser.add_argument("--run",default="lesson1")
    parser.add_argument("--evaluate",action="store_true")
    args=parser.parse_args()
    if not args.run.replace("-","").replace("_","").isalnum():
        parser.error("Use a folder name with letters, numbers, underscores or hyphens.")
    folder=ROOT/"runs"/args.run
    if args.evaluate:
        model=PPO.load(folder/"balance.zip",device="cpu")
    else:
        folder.mkdir(parents=True,exist_ok=False)
        (folder/"settings.json").write_text(json.dumps(vars(args),indent=2))
        env=Monitor(Balance(args.scene),str(folder/"episodes.monitor.csv"))
        model=PPO("MlpPolicy",env,learning_rate=.0005,n_steps=512,batch_size=64,
                  n_epochs=6,seed=args.seed,device="cpu",verbose=1,
                  policy_kwargs=dict(net_arch=[32,32],log_std_init=-1.3))
        model.learn(total_timesteps=args.steps,log_interval=4)
        model.save(folder/"balance.zip")
        env.close()
    evaluate(model,folder)
