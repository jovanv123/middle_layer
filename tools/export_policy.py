"""Export a trained policy (monorepo/mujoco/policies/<name>/policy.pt) to ONNX + golden data.

Writes into middle_layer/models/:
  policy.onnx   input "obs" [1, 64] float32 -> output "actions" [1, 8] float32
  env_cfg.json  the training env config of this policy (used by forrest_sim)
  golden.csv    obs_0..obs_63, act_0..act_7: PyTorch outputs for test observations.
                The C++ golden test (forrest_core/test/test_policy.cpp) checks ONNX Runtime
                reproduces them. This tests the NETWORK only, not the observation building.

Run with the monorepo venv:
  ~/Documents/RoboTUM/.venvs/forrest-monorepo/bin/python tools/export_policy.py \
      ~/Documents/RoboTUM/monorepo/mujoco/policies/robust_v1
"""

import argparse
import csv
import math
import shutil
from pathlib import Path

import torch

from forrest_mujoco.rl.checkpoint import load_actor

N_OBS, N_ACT, N_OBS_JOINTS = 64, 8, 20
MODELS = Path(__file__).resolve().parent.parent / "models"


def test_observations(n: int, seed: int) -> torch.Tensor:
    """Plausible observations in the trained layout (see ObsLayout in observation.hpp)."""
    g = torch.Generator().manual_seed(seed)
    u = lambda *shape, s=1.0: (torch.rand(*shape, generator=g) * 2 - 1) * s  # noqa: E731
    obs = torch.zeros(n, N_OBS)
    obs[:, 0:3] = u(n, 3, s=1.0) + torch.tensor([2.0, 0.0, 0.0])  # lin vel, walking forward
    obs[:, 3:6] = u(n, 3, s=1.0)                                   # ang vel
    grav = torch.tensor([0.0, 0.0, -1.0]) + u(n, 3, s=0.2)         # projected gravity, tilted
    obs[:, 6:9] = grav / grav.norm(dim=1, keepdim=True)
    obs[:, 9] = torch.rand(n, generator=g) * 6.5                   # command vx 0..6.5 m/s
    obs[:, 11] = u(n, s=0.5)                                       # command yaw rate
    obs[:, 12:32] = u(n, N_OBS_JOINTS, s=0.4)                      # joint pos - offset
    obs[:, 32:52] = u(n, N_OBS_JOINTS, s=4.0)                      # joint vel
    obs[:, 52:60] = u(n, N_ACT, s=1.5)                             # previous action
    phase = torch.rand(n, generator=g) * 2 * math.pi
    obs[:, 60], obs[:, 61] = torch.sin(phase), torch.cos(phase)    # gait clock
    obs[:, 62:64] = (torch.rand(n, 2, generator=g) > 0.5).float()  # foot contacts
    obs[0] = 0.0                                                   # standing still, upright
    obs[0, 8], obs[0, 61] = -1.0, 1.0
    return obs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("policy_dir", type=Path)
    ap.add_argument("--rows", type=int, default=350)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    actor = load_actor(args.policy_dir / "policy.pt", N_OBS, N_ACT).eval()
    MODELS.mkdir(exist_ok=True)

    torch.onnx.export(
        actor, (torch.zeros(1, N_OBS),), str(MODELS / "policy.onnx"),
        input_names=["obs"], output_names=["actions"], opset_version=17, dynamo=False,
    )

    obs = test_observations(args.rows, args.seed)
    with torch.no_grad():
        act = actor(obs)
    with open(MODELS / "golden.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([f"obs_{i}" for i in range(N_OBS)] + [f"act_{i}" for i in range(N_ACT)])
        for o, a in zip(obs.tolist(), act.tolist()):
            w.writerow([repr(x) for x in o + a])

    # The training sim's config for this policy: forrest_sim simulates exactly this robot.
    shutil.copy(args.policy_dir / "env_cfg.json", MODELS / "env_cfg.json")

    print(f"wrote policy.onnx, golden.csv ({args.rows} rows) and env_cfg.json to {MODELS} from {args.policy_dir}")


if __name__ == "__main__":
    main()
