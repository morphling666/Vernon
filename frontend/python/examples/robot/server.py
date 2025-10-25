import threading
from queue import Queue
from fastapi import FastAPI, Request
import uvicorn
import time

from engine.system import System
from engine.application import Application


class RobotExecutor(System):

    def __init__(self, robot, controller, observer=None):
        super().__init__(0.02)
        self._robot = robot
        self._observer = observer
        self._controller = controller
        self._last_ts = None  # Add this line to store the last timestamp

    def fixed_update(self):
        current_ts = time.time()
        if self._last_ts is not None:
            gap_ms = (current_ts - self._last_ts) * 1000
            print(f"Time gap since last fixed_update: {gap_ms:.3f} ms")

        cmd = self._controller.step(self._robot.get_joint_states())
        self._robot.set_joint_cmd(cmd)

    # def update(self):
    #     pass


# 全局命令队列
cmd_queue = Queue()

app = FastAPI()


@app.post("/cmd")
async def command(request: Request):
    data = await request.json()
    cmd = data.get("cmd")
    cmd_queue.put(cmd)
    return {"status": "ok", "cmd": cmd}


def start_web_server():
    uvicorn.run(app, host="0.0.0.0", port=8000)


class WebSystem(System):

    def __init__(self):
        super().__init__()
        # 启动 web 服务器线程
        self._terminate = False
        self._web_thread = threading.Thread(target=start_web_server,
                                            daemon=True)
        self._web_thread.start()
        self._last_ts = None  # Add this line to store the last timestamp

    # def fixed_update(self):
    #     current_ts = time.time()
    #     if self._last_ts is not None:
    #         gap_ms = (current_ts - self._last_ts) * 1000
    #         print(f"Web Time gap since last fixed_update: {gap_ms:.3f} ms")
    #     self._last_ts = current_ts

    def update(self):
        # recieve cmd here
        if self._terminate:
            return
        # 每帧检查队列
        while not cmd_queue.empty():
            cmd = cmd_queue.get()
            if cmd == "forward":
                print("Robot move forward")
                # 调用你的机器人控制逻辑
            elif cmd == "back":
                print("Robot move back")
            elif cmd == "left":
                print("Robot move left")
            elif cmd == "right":
                print("Robot move right")
            elif cmd == "exit":
                print("Robot terminate")
                self._terminate = True
            else:
                print(f"Unknown cmd: {cmd}")

    def is_closed(self):
        return self._terminate


class RobotServer(Application):

    def __init__(self, name) -> None:
        super().__init__()
        self.name = name
        self.web_sys = WebSystem()
        self.add_system(system=self.web_sys)

    def add_executor(self, executor):
        self.add_system(system=executor)

    def is_terminate(self):
        return self.web_sys.is_closed()
