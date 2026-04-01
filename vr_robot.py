import asyncio
import websockets
import json
import time
import numpy as np
import ikpy.chain
from lerobot.robots.alohamini import LeKiwiClient, LeKiwiClientConfig

PI_IP = "10.0.0.132"
ROBOT_FPS = 30.0

# 1. LOAD THE URDF
print("⏳ Loading URDF Physics Model...")
try:
    temp_chain = ikpy.chain.Chain.from_urdf_file("so101.urdf")
    num_links = len(temp_chain.links)
    # Mask: Pan, Lift, Elbow, Flex = True | Base, Roll, EndEffector = False
    mask = [False, True, True, True, True, False] + [False]*(num_links - 6)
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

# --- SHARED MEMORY ---
vr_state = {
    'forward': 0.0, 'turn': 0.0, 'lift': 0.0,
    'l_trig': 0.0, 'l_grip': 0.0, 'r_trig': 0.0, 'r_grip': 0.0,
    'l_pose': [0, 0, 0], 'r_pose': [0, 0, 0],
    'l_clutch': 0, 'r_clutch': 0, 'connected': False
}

l_claw_val = commanded_state.get('arm_left_gripper.pos', 50.0)
r_claw_val = commanded_state.get('arm_right_gripper.pos', 50.0)

# TASK 1: THE VR LISTENER (90Hz)
async def vr_handler(websocket):
    global vr_state
    print("🟢 Quest 2 Connected! BOTH ARMS ARE LIVE. (X=Left, A=Right)")
    vr_state['connected'] = True
    try:
        async for message in websocket:
            data = json.loads(message)
            l_pose = data.get('leftPose', {})
            r_pose = data.get('rightPose', {})
            vr_state['forward'] = -data.get('rightJoy', {}).get('y', 0.0) * 0.3
            vr_state['turn'] = -data.get('rightJoy', {}).get('x', 0.0) * 20.0      
            vr_state['lift'] = -data.get('leftJoy', {}).get('y', 0.0) * 600.0
            vr_state['l_trig'] = data.get('leftBtns', {}).get('trigger', 0.0)
            vr_state['l_grip'] = data.get('leftBtns', {}).get('grip', 0.0)
            vr_state['r_trig'] = data.get('rightBtns', {}).get('trigger', 0.0)
            vr_state['r_grip'] = data.get('rightBtns', {}).get('grip', 0.0)
            vr_state['l_clutch'] = data.get('leftBtns', {}).get('clutch', 0)
            vr_state['r_clutch'] = data.get('rightBtns', {}).get('clutch', 0)
            vr_state['l_pose'] = [l_pose.get('x', 0), l_pose.get('y', 0), l_pose.get('z', 0)]
            vr_state['r_pose'] = [r_pose.get('x', 0), r_pose.get('y', 0), r_pose.get('z', 0)]
    except websockets.exceptions.ConnectionClosed:
        vr_state['connected'] = False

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
    
    r_clutch_active = False
    r_vr_anchor = [0,0,0]; r_robot_anchor = [0,0,0]; r_last_ik = [0]*num_links; r_fixed_roll = 0.0
    
    l_clutch_active = False
    l_vr_anchor = [0,0,0]; l_robot_anchor = [0,0,0]; l_last_ik = [0]*num_links; l_fixed_roll = 0.0
    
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
            
            commanded_state['arm_left_gripper.pos'] = max(0.0, min(100.0, l_claw_val))
            commanded_state['arm_right_gripper.pos'] = max(0.0, min(100.0, r_claw_val))

            # --- RIGHT ARM ---
            if vr_state['r_clutch'] == 1:
                if not r_clutch_active:
                    r_clutch_active = True
                    r_vr_anchor = vr_state['r_pose']
                    r_raw = [0, np.radians(commanded_state['arm_right_shoulder_pan.pos']), 
                               np.radians(commanded_state['arm_right_shoulder_lift.pos']),
                               np.radians(commanded_state['arm_right_elbow_flex.pos']),
                               np.radians(commanded_state['arm_right_wrist_flex.pos']), 0] + [0]*(num_links-6)
                    r_last_ik = clamp_to_bounds(arm_chain, r_raw) # CRASH FIX
                    r_robot_anchor = arm_chain.forward_kinematics(r_last_ik)[:3, 3]
                    r_fixed_roll = commanded_state.get('arm_right_wrist_roll.pos', 0)

                target = [r_robot_anchor[0] - (vr_state['r_pose'][2] - r_vr_anchor[2]),
                          r_robot_anchor[1] - (vr_state['r_pose'][0] - r_vr_anchor[0]),
                          r_robot_anchor[2] + (vr_state['r_pose'][1] - r_vr_anchor[1])]
                
                ik = await asyncio.to_thread(arm_chain.inverse_kinematics, target, initial_position=r_last_ik)
                r_last_ik = ik
                ik_deg = [np.degrees(a) for a in ik]
                commanded_state['arm_right_shoulder_pan.pos'] = ik_deg[1]
                commanded_state['arm_right_shoulder_lift.pos'] = ik_deg[2]
                commanded_state['arm_right_elbow_flex.pos'] = ik_deg[3]
                commanded_state['arm_right_wrist_flex.pos'] = ik_deg[4]
                commanded_state['arm_right_wrist_roll.pos'] = r_fixed_roll
            else:
                r_clutch_active = False

            # --- LEFT ARM ---
            if vr_state['l_clutch'] == 1:
                if not l_clutch_active:
                    l_clutch_active = True
                    l_vr_anchor = vr_state['l_pose']
                    l_raw = [0, np.radians(commanded_state['arm_left_shoulder_pan.pos']), 
                               np.radians(commanded_state['arm_left_shoulder_lift.pos']),
                               np.radians(commanded_state['arm_left_elbow_flex.pos']),
                               np.radians(commanded_state['arm_left_wrist_flex.pos']), 0] + [0]*(num_links-6)
                    l_last_ik = clamp_to_bounds(arm_chain, l_raw) # CRASH FIX
                    l_robot_anchor = arm_chain.forward_kinematics(l_last_ik)[:3, 3]
                    l_fixed_roll = commanded_state.get('arm_left_wrist_roll.pos', 0)

                target = [l_robot_anchor[0] - (vr_state['l_pose'][2] - l_vr_anchor[2]),
                          l_robot_anchor[1] - (vr_state['l_pose'][0] - l_vr_anchor[0]),
                          l_robot_anchor[2] + (vr_state['l_pose'][1] - l_vr_anchor[1])]
                
                ik = await asyncio.to_thread(arm_chain.inverse_kinematics, target, initial_position=l_last_ik)
                l_last_ik = ik
                ik_deg = [np.degrees(a) for a in ik]
                commanded_state['arm_left_shoulder_pan.pos'] = ik_deg[1]
                commanded_state['arm_left_shoulder_lift.pos'] = ik_deg[2]
                commanded_state['arm_left_elbow_flex.pos'] = ik_deg[3]
                commanded_state['arm_left_wrist_flex.pos'] = ik_deg[4]
                commanded_state['arm_left_wrist_roll.pos'] = l_fixed_roll
            else:
                l_clutch_active = False

            for key, val in commanded_state.items(): action[key] = val
            robot.send_action(action)
            l_on = 'ON' if vr_state['l_clutch'] else 'OFF'
            r_on = 'ON' if vr_state['r_clutch'] else 'OFF'
            print(f"\rLEFT [{l_on}] | RIGHT [{r_on}] | Drive: {vr_state['forward']:+.1f}".ljust(60), end="", flush=True)
        else:
            robot.send_action({'x.vel': 0.0, 'y.vel': 0.0, 'theta.vel': 0.0, 'lift_axis.vel': 0.0})

        await asyncio.sleep(max(1.0 / ROBOT_FPS - (time.perf_counter() - t0), 0.0))

async def main():
    asyncio.create_task(robot_loop())
    async with websockets.serve(vr_handler, "0.0.0.0", 8765): await asyncio.Future()

if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: robot.send_action({'x.vel': 0.0, 'y.vel': 0.0, 'theta.vel': 0.0, 'lift_axis.vel': 0.0})
