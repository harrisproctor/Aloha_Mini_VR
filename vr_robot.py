import asyncio
import websockets
import json
import time
import numpy as np
import ikpy.chain
from scipy.spatial.transform import Rotation
from lerobot.robots.alohamini import LeKiwiClient, LeKiwiClientConfig

PI_IP = "10.0.0.132"
ROBOT_FPS = 30.0

CAMERA_LATEST = {}   # shared: camera_fetcher writes, camera_ws_handler reads

# Wrist control tuning — flip sign if motion is backwards
WRIST_FLEX_SCALE = -1.0   # degrees of wrist_flex per degree of controller pitch
WRIST_ROLL_SCALE = 1.0   # degrees of wrist_roll per degree of controller roll

# 1. LOAD THE URDF
print("⏳ Loading URDF Physics Model...")
try:
    temp_chain = ikpy.chain.Chain.from_urdf_file("so101.urdf")
    num_links = len(temp_chain.links)
    # IK controls Pan, Lift, Elbow only — wrist is driven directly from controller orientation
    mask = [False, True, True, True, False, False] + [False]*(num_links - 6)
    arm_chain = ikpy.chain.Chain.from_urdf_file("so101.urdf", active_links_mask=mask)
    print(f"✅ IK Chain Loaded! Ready for Bimanual Control.")
except Exception as e:
    print(f"❌ URDF Error: {e}")
    exit()

def setup_robot():
    print(f"🔌 Connecting to Aloha Mini at {PI_IP}...")
    robot = LeKiwiClient(LeKiwiClientConfig(remote_ip=PI_IP, id="my_alohamini"))
    robot.connect()
    print("✅ Robot Connected!")
    return robot

robot = setup_robot()
initial_obs = robot.get_observation()
commanded_state = {k: v for k, v in initial_obs.items() if 'arm_' in k and '.pos' in k}
initial_arm_state = dict(commanded_state)  # snapshot for Y/B reset

# --- SHARED MEMORY ---
vr_state = {
    'forward': 0.0, 'turn': 0.0, 'lift': 0.0,
    'l_trig': 0.0, 'l_grip': 0.0, 'r_trig': 0.0, 'r_grip': 0.0,
    'l_pose': [0, 0, 0], 'r_pose': [0, 0, 0],
    'l_ori': [0, 0, 0, 1], 'r_ori': [0, 0, 0, 1],   # quaternions [x,y,z,w]
    'l_clutch': 0, 'r_clutch': 0, 'l_reset': 0, 'r_reset': 0, 'headYaw': 0.0, 'connected': False
}

l_claw_val = commanded_state.get('arm_left_gripper.pos', 50.0)
r_claw_val = commanded_state.get('arm_right_gripper.pos', 50.0)

# TASK 1: THE VR LISTENER (90Hz) + camera pusher (15Hz) on same socket
async def vr_handler(websocket):
    global vr_state
    print("🟢 Quest 2 Connected! BOTH ARMS ARE LIVE. (X=Left, A=Right)")
    vr_state['connected'] = True

    async def push_cameras():
        while True:
            if CAMERA_LATEST:
                try:
                    await websocket.send(json.dumps({'cameras': CAMERA_LATEST}))
                except websockets.exceptions.ConnectionClosed:
                    break
            await asyncio.sleep(1 / 15)

    cam_task = asyncio.create_task(push_cameras())
    try:
        async for message in websocket:
            data = json.loads(message)
            l_pose = data.get('leftPose', {})
            r_pose = data.get('rightPose', {})
            l_ori  = data.get('leftOri',  {})
            r_ori  = data.get('rightOri', {})
            vr_state['forward'] = -data.get('rightJoy', {}).get('y', 0.0) * 0.3
            vr_state['turn']    = -data.get('rightJoy', {}).get('x', 0.0) * 20.0
            vr_state['lift']    = -data.get('leftJoy',  {}).get('y', 0.0) * 600.0
            vr_state['l_trig']  = data.get('leftBtns',  {}).get('trigger', 0.0)
            vr_state['l_grip']  = data.get('leftBtns',  {}).get('grip',    0.0)
            vr_state['r_trig']  = data.get('rightBtns', {}).get('trigger', 0.0)
            vr_state['r_grip']  = data.get('rightBtns', {}).get('grip',    0.0)
            vr_state['l_clutch']= data.get('leftBtns',  {}).get('clutch',  0)
            vr_state['r_clutch']= data.get('rightBtns', {}).get('clutch',  0)
            vr_state['l_reset'] = data.get('leftBtns',  {}).get('reset',   0)
            vr_state['r_reset'] = data.get('rightBtns', {}).get('reset',   0)
            vr_state['headYaw'] = data.get('headYaw', 0.0)
            vr_state['l_pose']  = [l_pose.get('x', 0), l_pose.get('y', 0), l_pose.get('z', 0)]
            vr_state['r_pose']  = [r_pose.get('x', 0), r_pose.get('y', 0), r_pose.get('z', 0)]
            vr_state['l_ori']   = [l_ori.get('x', 0), l_ori.get('y', 0), l_ori.get('z', 0), l_ori.get('w', 1)]
            vr_state['r_ori']   = [r_ori.get('x', 0), r_ori.get('y', 0), r_ori.get('z', 0), r_ori.get('w', 1)]
    except websockets.exceptions.ConnectionClosed:
        vr_state['connected'] = False
    finally:
        cam_task.cancel()

# Helper to sanitize joint angles against URDF bounds
def clamp_to_bounds(chain, angles):
    clamped = list(angles)
    for i, link in enumerate(chain.links):
        if hasattr(link, 'bounds') and link.bounds is not None:
            clamped[i] = max(link.bounds[0], min(link.bounds[1], clamped[i]))
    return clamped

# TASK 2: THE ROBOT DRIVER (30Hz)
async def robot_loop():
    global l_claw_val, r_claw_val, commanded_state

    r_clutch_active = False; r_clutch_prev = 0; r_reset_prev = 0; r_resetting = False
    r_vr_anchor = [0,0,0]; r_robot_anchor = [0,0,0]; r_last_ik = [0]*num_links; r_yaw_anchor = 0.0
    r_ori_anchor = Rotation.identity(); r_wrist_flex_anchor = 0.0; r_wrist_roll_anchor = 0.0

    l_clutch_active = False; l_clutch_prev = 0; l_reset_prev = 0; l_resetting = False
    l_vr_anchor = [0,0,0]; l_robot_anchor = [0,0,0]; l_last_ik = [0]*num_links; l_yaw_anchor = 0.0
    l_ori_anchor = Rotation.identity(); l_wrist_flex_anchor = 0.0; l_wrist_roll_anchor = 0.0

    RESET_ALPHA = 0.08  # lerp speed: ~1 second settle at 30Hz
    RESET_THRESH = 0.3  # degrees — stop lerping when this close

    while True:
        t0 = time.perf_counter()
        if vr_state['connected']:
            action = {
                'x.vel': vr_state['forward'], 'y.vel': 0.0,
                'theta.vel': vr_state['turn'], 'lift_axis.vel': vr_state['lift']
            }

            # Claws
            claw_speed = 1.0
            if vr_state['l_trig'] > 0.1: l_claw_val -= claw_speed * vr_state['l_trig']
            elif vr_state['l_grip'] > 0.1: l_claw_val += claw_speed * vr_state['l_grip']
            if vr_state['r_trig'] > 0.1: r_claw_val -= claw_speed * vr_state['r_trig']
            elif vr_state['r_grip'] > 0.1: r_claw_val += claw_speed * vr_state['r_grip']

            commanded_state['arm_left_gripper.pos']  = max(0.0, min(100.0, l_claw_val))
            commanded_state['arm_right_gripper.pos'] = max(0.0, min(100.0, r_claw_val))

            # --- RESET (Y=left arm, B=right arm): lerp arm back to session-start position ---
            l_reset_btn = vr_state['l_reset']
            r_reset_btn = vr_state['r_reset']
            if l_reset_btn == 1 and l_reset_prev == 0:
                l_clutch_active = False
                l_resetting = True
                print("\n🔄 LEFT arm returning to initial position")
            if r_reset_btn == 1 and r_reset_prev == 0:
                r_clutch_active = False
                r_resetting = True
                print("\n🔄 RIGHT arm returning to initial position")
            l_reset_prev = l_reset_btn
            r_reset_prev = r_reset_btn

            if l_resetting:
                done = True
                for k, v in initial_arm_state.items():
                    if 'left' in k:
                        curr = commanded_state[k]
                        nxt = curr + RESET_ALPHA * (v - curr)
                        commanded_state[k] = nxt
                        if abs(nxt - v) > RESET_THRESH:
                            done = False
                l_claw_val = commanded_state['arm_left_gripper.pos']
                if done:
                    l_resetting = False

            if r_resetting:
                done = True
                for k, v in initial_arm_state.items():
                    if 'right' in k:
                        curr = commanded_state[k]
                        nxt = curr + RESET_ALPHA * (v - curr)
                        commanded_state[k] = nxt
                        if abs(nxt - v) > RESET_THRESH:
                            done = False
                r_claw_val = commanded_state['arm_right_gripper.pos']
                if done:
                    r_resetting = False

            # --- RIGHT ARM (A button toggles) ---
            r_clutch_btn = vr_state['r_clutch']
            if r_clutch_btn == 1 and r_clutch_prev == 0:  # rising edge → toggle
                if not r_clutch_active:
                    r_clutch_active = True
                    r_vr_anchor   = vr_state['r_pose']
                    r_yaw_anchor  = vr_state['headYaw']
                    r_ori_anchor  = Rotation.from_quat(vr_state['r_ori'])
                    r_wrist_flex_anchor = commanded_state.get('arm_right_wrist_flex.pos', 0.0)
                    r_wrist_roll_anchor = commanded_state.get('arm_right_wrist_roll.pos', 0.0)
                    r_raw = [0, np.radians(commanded_state['arm_right_shoulder_pan.pos']),
                               np.radians(commanded_state['arm_right_shoulder_lift.pos']),
                               np.radians(commanded_state['arm_right_elbow_flex.pos']),
                               np.radians(r_wrist_flex_anchor), 0] + [0]*(num_links-6)
                    r_last_ik = clamp_to_bounds(arm_chain, r_raw)  # CRASH FIX
                    r_robot_anchor = arm_chain.forward_kinematics(r_last_ik)[:3, 3]
                else:
                    r_clutch_active = False
            r_clutch_prev = r_clutch_btn

            if r_clutch_active:
                # Position: rotate horizontal delta into headset-forward frame
                dvr_x = vr_state['r_pose'][0] - r_vr_anchor[0]
                dvr_z = vr_state['r_pose'][2] - r_vr_anchor[2]
                cy, sy = np.cos(r_yaw_anchor), np.sin(r_yaw_anchor)
                dx_local = dvr_x * cy - dvr_z * sy
                dz_local = dvr_x * sy + dvr_z * cy
                target = [r_robot_anchor[0] - dz_local,
                          r_robot_anchor[1] - dx_local,
                          r_robot_anchor[2] + (vr_state['r_pose'][1] - r_vr_anchor[1])]

                # Wrist: delta rotation from anchor orientation
                # gripSpace axes: pitch around X = wrist flex, roll around Z = wrist roll
                delta_euler = (r_ori_anchor.inv() * Rotation.from_quat(vr_state['r_ori'])).as_euler('xyz', degrees=True)
                r_wrist_flex = np.clip(r_wrist_flex_anchor + delta_euler[0] * WRIST_FLEX_SCALE, -110, 110)
                r_wrist_roll = np.clip(r_wrist_roll_anchor + delta_euler[2] * WRIST_ROLL_SCALE, -110, 110)

                ik = await asyncio.to_thread(arm_chain.inverse_kinematics, target, initial_position=r_last_ik)
                r_last_ik = list(ik)
                r_last_ik[4] = np.radians(r_wrist_flex)  # keep IK FK state consistent

                ik_deg = [np.degrees(a) for a in ik]
                commanded_state['arm_right_shoulder_pan.pos']  = ik_deg[1]
                commanded_state['arm_right_shoulder_lift.pos'] = ik_deg[2]
                commanded_state['arm_right_elbow_flex.pos']    = ik_deg[3]
                commanded_state['arm_right_wrist_flex.pos']    = r_wrist_flex
                commanded_state['arm_right_wrist_roll.pos']    = r_wrist_roll

            # --- LEFT ARM (X button toggles) ---
            l_clutch_btn = vr_state['l_clutch']
            if l_clutch_btn == 1 and l_clutch_prev == 0:  # rising edge → toggle
                if not l_clutch_active:
                    l_clutch_active = True
                    l_vr_anchor   = vr_state['l_pose']
                    l_yaw_anchor  = vr_state['headYaw']
                    l_ori_anchor  = Rotation.from_quat(vr_state['l_ori'])
                    l_wrist_flex_anchor = commanded_state.get('arm_left_wrist_flex.pos', 0.0)
                    l_wrist_roll_anchor = commanded_state.get('arm_left_wrist_roll.pos', 0.0)
                    l_raw = [0, np.radians(commanded_state['arm_left_shoulder_pan.pos']),
                               np.radians(commanded_state['arm_left_shoulder_lift.pos']),
                               np.radians(commanded_state['arm_left_elbow_flex.pos']),
                               np.radians(l_wrist_flex_anchor), 0] + [0]*(num_links-6)
                    l_last_ik = clamp_to_bounds(arm_chain, l_raw)  # CRASH FIX
                    l_robot_anchor = arm_chain.forward_kinematics(l_last_ik)[:3, 3]
                else:
                    l_clutch_active = False
            l_clutch_prev = l_clutch_btn

            if l_clutch_active:
                # Position: rotate horizontal delta into headset-forward frame
                dvr_x = vr_state['l_pose'][0] - l_vr_anchor[0]
                dvr_z = vr_state['l_pose'][2] - l_vr_anchor[2]
                cy, sy = np.cos(l_yaw_anchor), np.sin(l_yaw_anchor)
                dx_local = dvr_x * cy - dvr_z * sy
                dz_local = dvr_x * sy + dvr_z * cy
                target = [l_robot_anchor[0] - dz_local,
                          l_robot_anchor[1] - dx_local,
                          l_robot_anchor[2] + (vr_state['l_pose'][1] - l_vr_anchor[1])]

                # Wrist: delta rotation from anchor orientation
                delta_euler = (l_ori_anchor.inv() * Rotation.from_quat(vr_state['l_ori'])).as_euler('xyz', degrees=True)
                l_wrist_flex = np.clip(l_wrist_flex_anchor + delta_euler[0] * WRIST_FLEX_SCALE, -110, 110)
                l_wrist_roll = np.clip(l_wrist_roll_anchor + delta_euler[2] * WRIST_ROLL_SCALE, -110, 110)

                ik = await asyncio.to_thread(arm_chain.inverse_kinematics, target, initial_position=l_last_ik)
                l_last_ik = list(ik)
                l_last_ik[4] = np.radians(l_wrist_flex)  # keep IK FK state consistent

                ik_deg = [np.degrees(a) for a in ik]
                commanded_state['arm_left_shoulder_pan.pos']  = ik_deg[1]
                commanded_state['arm_left_shoulder_lift.pos'] = ik_deg[2]
                commanded_state['arm_left_elbow_flex.pos']    = ik_deg[3]
                commanded_state['arm_left_wrist_flex.pos']    = l_wrist_flex
                commanded_state['arm_left_wrist_roll.pos']    = l_wrist_roll

            for key, val in commanded_state.items(): action[key] = val
            robot.send_action(action)
            l_on = 'ON' if l_clutch_active else 'OFF'
            r_on = 'ON' if r_clutch_active else 'OFF'
            print(f"\rLEFT [{l_on}] | RIGHT [{r_on}] | Drive: {vr_state['forward']:+.1f}".ljust(60), end="", flush=True)
        else:
            robot.send_action({'x.vel': 0.0, 'y.vel': 0.0, 'theta.vel': 0.0, 'lift_axis.vel': 0.0})

        await asyncio.sleep(max(1.0 / ROBOT_FPS - (time.perf_counter() - t0), 0.0))

async def camera_fetcher():
    """Connects to Pi camera server and keeps CAMERA_LATEST up to date."""
    global CAMERA_LATEST
    uri = f"ws://{PI_IP}:8767"
    while True:
        try:
            async with websockets.connect(uri) as ws:
                print("📷 Camera stream connected")
                async for msg in ws:
                    CAMERA_LATEST = json.loads(msg)
        except Exception as e:
            print(f"📷 Camera disconnected ({e}), retrying in 2s...")
            await asyncio.sleep(2)

async def main():
    asyncio.create_task(robot_loop())
    asyncio.create_task(camera_fetcher())
    async with websockets.serve(vr_handler, "0.0.0.0", 8765):
        await asyncio.Future()

if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: robot.send_action({'x.vel': 0.0, 'y.vel': 0.0, 'theta.vel': 0.0, 'lift_axis.vel': 0.0})
