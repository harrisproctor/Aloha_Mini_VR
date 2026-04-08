Here is an example of 2 scripts. one is a teleop script using two leader arms. The other is a recording script for creating teleop datasets using two leader arms. This example is meant to help you create a record script using our vr teleop set up.



Teleop Script: import argparse
import inspect
import os
import time

from lerobot.robots.alohamini import LeKiwiClient, LeKiwiClientConfig
from lerobot.teleoperators.keyboard.teleop_keyboard import KeyboardTeleop, KeyboardTeleopConfig
from lerobot.teleoperators.bi_so_leader import BiSOLeader, BiSOLeaderConfig
from lerobot.teleoperators.so_leader import SOLeaderConfig
from lerobot.utils.robot_utils import precise_sleep
from lerobot.utils.visualization_utils import init_rerun, log_rerun_data

# ============ Parameter Section ============ #
parser = argparse.ArgumentParser()
parser.add_argument("--no_robot", action="store_true", help="Do not connect robot, only print actions")
parser.add_argument("--no_leader", action="store_true", help="Do not connect leader arm, only perform keyboard-controlled actions.")
parser.add_argument("--fps", type=int, default=30, help="Main loop frequency (frames per second)")
parser.add_argument("--remote_ip", type=str, default="127.0.0.1", help="LeKiwi host IP address")
parser.add_argument("--leader_id", type=str, default="so101_leader_bi", help="Leader arm device ID")
parser.add_argument(
    "--arm_profile",
    type=str,
    default="so-arm-5dof",
    choices=["so-arm-5dof", "am-arm-6dof"],
    help="Arm profile selector used for both leader and follower consistency.",
)

args = parser.parse_args()

NO_ROBOT = args.no_robot
NO_LEADER = args.no_leader
FPS = args.fps
# ========================================== #

if NO_ROBOT:
    print("🧪 NO_ROBOT mode enabled: robot will not connect, only print actions.")

if NO_LEADER:
    print("🧪 NO_LEADER mode enabled: leader arm will not connect, only print actions.")
# Create configs
robot_config = LeKiwiClientConfig(remote_ip=args.remote_ip, id="my_alohamini")
bi_cfg = BiSOLeaderConfig(
    left_arm_config=SOLeaderConfig(
        port="/dev/ttyACM1",
        arm_profile=args.arm_profile,
    ),
    right_arm_config=SOLeaderConfig(
        port="/dev/ttyACM0",
        arm_profile=args.arm_profile,
    ),
    id=args.leader_id,
)
leader = BiSOLeader(bi_cfg)
keyboard_config = KeyboardTeleopConfig(id="my_laptop_keyboard")
keyboard = KeyboardTeleop(keyboard_config)
robot = LeKiwiClient(robot_config)

# Connection logic
if not NO_ROBOT:
    robot.connect()
else:
    print("🧪 robot.connect() skipped, only printing actions.")

if not NO_LEADER:
    leader.connect()
else:
    print("🧪 robot.connect() skipped, only printing actions.")

keyboard.connect()



init_rerun(session_name="lekiwi_teleop")

if not robot.is_connected or not leader.is_connected or not keyboard.is_connected:
    print("⚠️ Warning: Some devices are not connected! Still running for debug.")

# Main loop
while True:
    t0 = time.perf_counter()

    observation = robot.get_observation() if not NO_ROBOT else {}
    arm_actions = leader.get_action() if not NO_LEADER else {}
    arm_actions = {f"arm_{k}": v for k, v in arm_actions.items()}
    keyboard_keys = keyboard.get_action()
    base_action = robot._from_keyboard_to_base_action(keyboard_keys)
    lift_action = robot._from_keyboard_to_lift_action(keyboard_keys)

    action = {**arm_actions, **base_action, **lift_action}
    log_rerun_data(observation, action)

    if not NO_ROBOT:
        robot.send_action(action)

    precise_sleep(max(1.0 / FPS - (time.perf_counter() - t0), 0.0))
    loop_dt = time.perf_counter() - t0
    loop_fps = 1.0 / loop_dt if loop_dt > 0 else float("inf")

    if NO_ROBOT:
        print(f"[fps={loop_fps:.1f}] [NO_ROBOT] action → {action}")
    else:
        print(f"[fps={loop_fps:.1f}] Sent action → {action}")











Record Example:
import time
import argparse

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.robots.alohamini.config_lekiwi import LeKiwiClientConfig
from lerobot.robots.alohamini.lekiwi_client import LeKiwiClient
from lerobot.utils.robot_utils import precise_sleep
from lerobot.utils.utils import log_say

parser = argparse.ArgumentParser(description="Replay a LeRobot dataset episode")
parser.add_argument("--dataset", type=str, required=True,
                    help="Dataset repo_id, e.g. liyitenga/record_20250914225057")
parser.add_argument("--episode", type=int, default=0,
                    help="Episode index to replay (default 0)")
parser.add_argument("--remote_ip", type=str, default="127.0.0.1", help="LeKiwi host IP address")
parser.add_argument("--robot_id", type=str, default="lekiwi", help="Robot ID")



args = parser.parse_args()


robot_config = LeKiwiClientConfig(remote_ip=args.remote_ip, id=args.robot_id)
robot = LeKiwiClient(robot_config)


#dataset = LeRobotDataset("liyitenga/record_20250914225057", episodes=[EPISODE_IDX])
dataset = LeRobotDataset(args.dataset, episodes=[args.episode])
actions = dataset.hf_dataset.select_columns("action")
#print(f"Dataset loaded with id: {dataset.repo_id}, num_frames: {dataset.num_frames}")

robot.connect()

if not robot.is_connected:
    raise ValueError("Robot is not connected!")

#log_say(f"Replaying episode {args.episode} from {args.dataset}")
print(f"Replaying episode {args.episode} from {args.dataset}")
for idx in range(dataset.num_frames):
    t0 = time.perf_counter()

    action = {
        name: float(actions[idx]["action"][i]) for i, name in enumerate(dataset.features["action"]["names"])
    }

    print(f"replay_bi.action:{action}")
    robot.send_action(action)

    precise_sleep(max(1.0 / dataset.fps - (time.perf_counter() - t0), 0.0))

robot.disconnect()
