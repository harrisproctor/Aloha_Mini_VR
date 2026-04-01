import asyncio
import websockets
import json

async def handler(websocket):
    print("🟢 Quest 2 Connected!")
    try:
        async for message in websocket:
            data = json.loads(message)
            left_y = data.get('leftJoy', {}).get('y', 0.0)
            right_x = data.get('rightJoy', {}).get('x', 0.0)
            right_y = data.get('rightJoy', {}).get('y', 0.0)
            
            # Print the live joystick data to the terminal
            print(f"\rLift (Left Y): {left_y:+.2f} | Drive (Right Y): {right_y:+.2f} | Turn (Right X): {right_x:+.2f}        ", end="", flush=True)
            
    except websockets.exceptions.ConnectionClosed:
        print("\n🔴 Quest 2 Disconnected.")

async def main():
    print("🚀 Starting VR Telemetry Server on ws://localhost:8765...")
    # 0.0.0.0 lets it listen to the ADB bridge
    async with websockets.serve(handler, "0.0.0.0", 8765):
        await asyncio.Future()

if __name__ == "__main__":
    asyncio.run(main())
