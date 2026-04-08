import asyncio
import websockets
import cv2
import base64
import json
import concurrent.futures

# /dev/video0,2,4,6 are the capture nodes for each Innomaker USB cam
CAMERA_DEVICES = [0, 2, 4, 6]
executor = concurrent.futures.ThreadPoolExecutor(max_workers=4)

def read_frame(cap):
    ret, frame = cap.read()
    if not ret:
        return None
    _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return base64.b64encode(buf).decode('ascii')

async def camera_handler(websocket):
    caps = []
    for dev in CAMERA_DEVICES:
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        cap.set(cv2.CAP_PROP_FPS, 15)
        caps.append(cap)

    opened = [CAMERA_DEVICES[i] for i, c in enumerate(caps) if c.isOpened()]
    print(f"Client connected. Open cameras: /dev/video{opened}")

    try:
        loop = asyncio.get_event_loop()
        while True:
            t0 = loop.time()
            tasks = [loop.run_in_executor(executor, read_frame, c) for c in caps]
            results = await asyncio.gather(*tasks)
            frames = {f'cam{i}': d for i, d in enumerate(results) if d is not None}
            if frames:
                await websocket.send(json.dumps(frames))
            await asyncio.sleep(max(0, 1/15 - (loop.time() - t0)))
    except websockets.exceptions.ConnectionClosed:
        print("Client disconnected")
    finally:
        for cap in caps:
            cap.release()

async def main():
    print("📷 Camera server listening on 0.0.0.0:8767 ...")
    async with websockets.serve(camera_handler, "0.0.0.0", 8767):
        await asyncio.Future()

asyncio.run(main())
