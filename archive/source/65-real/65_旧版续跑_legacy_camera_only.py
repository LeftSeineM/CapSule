"""Record SDK images alongside the sole existing heartbeat."""
import json
from pathlib import Path
import time
from types import SimpleNamespace
from x2robot.channel_manager import RobotChannelManager
from x2robot.sdk import HeadCameraStub, LeftArmCameraStub, RightArmCameraStub, SystemStub
from sdk65_recording import Take

base=Path.home()/"cap_runs"
manager=RobotChannelManager("127.0.0.1:50051")
channels={k:manager.get_channel(k) for k in ("sensor","head_camera","left_arm_camera","right_arm_camera")}
client=SimpleNamespace(system=SystemStub(channels["sensor"]),head_camera=HeadCameraStub(channels["head_camera"]),
                       left_arm_camera=LeftArmCameraStub(channels["left_arm_camera"]),
                       right_arm_camera=RightArmCameraStub(channels["right_arm_camera"]))
take=Take(client,base/"legacy65-1213-tower-retreat")
try:
    take.start()
    print("ready",flush=True)
    deadline=time.monotonic()+90
    while take.healthy() and time.monotonic()<deadline and not (take.root/"finish.request").exists():
        time.sleep(.12)
    print(json.dumps(take.finish()),flush=True)
finally:
    manager.close_all()
