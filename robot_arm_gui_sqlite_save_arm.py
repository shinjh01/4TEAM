import tkinter as tk
from tkinter import ttk, messagebox

from pathlib import Path
import math
import time

import numpy as np
import socket
import sqlite3
from datetime import datetime

import ikpy.chain

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


# =========================================================
# 전역 변수
# =========================================================

ser = None

# Wi-Fi / TCP 설정
ESP_IP = "192.168.0.89"
ESP_PORT = 5000


class WifiSocketAdapter:
    """기존 ser.write()/ser.is_open 구조를 그대로 쓰기 위한 TCP 어댑터"""

    def __init__(self, host, port, timeout=3.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None
        self.is_open = False

    def open(self):
        self.close()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect((self.host, self.port))
        self.sock.settimeout(None)
        self.is_open = True

    def write(self, data):
        if not self.is_open or self.sock is None:
            raise ConnectionError("ESP32 Wi-Fi가 연결되지 않았습니다.")
        self.sock.sendall(data)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except:
                pass
        self.sock = None
        self.is_open = False

baseAngle = 90
shoulderAngle = 90
upperarmAngle = 90
forearmAngle = 90

# 속도 1~100
# 숫자가 클수록 빠름
robotSpeed = 50

send_job = None

# =========================================================
# [추가] SQLite DB / 라인트레이싱 시간 기록
# =========================================================

DB_PATH = Path(__file__).parent / "robot_log.db"

line_start_time = None
line_start_perf = None
line_end_time = None
line_elapsed_time = None


def init_db():
    """DB와 기록 테이블이 없으면 자동 생성"""
    with sqlite3.connect(DB_PATH) as conn:
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS robot_run_log (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                base_angle INTEGER NOT NULL,
                shoulder_angle INTEGER NOT NULL,
                upperarm_angle INTEGER NOT NULL,
                forearm_angle INTEGER NOT NULL,
                robot_speed INTEGER NOT NULL,
                start_time TEXT NOT NULL,
                end_time TEXT NOT NULL,
                elapsed_time REAL NOT NULL
            )
            """
        )
        conn.commit()


def start_line_tracking():
    """라인트레이싱카 출발 시간 기록"""
    global line_start_time, line_start_perf
    global line_end_time, line_elapsed_time

    line_start_time = datetime.now()
    line_start_perf = time.perf_counter()
    line_end_time = None
    line_elapsed_time = None

    start_time_value.config(
        text=line_start_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    )

    end_time_value.config(text="-")
    elapsed_time_value.config(text="-")

    print(
        "LINE START :",
        line_start_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    )


def finish_line_tracking():
    """도착 시간과 소요 시간만 기록. DB 저장은 Save Arm Position에서 수행"""
    global line_start_time, line_start_perf
    global line_end_time, line_elapsed_time

    if line_start_time is None or line_start_perf is None:
        messagebox.showwarning(
            "Warning",
            "먼저 Start 버튼으로 출발 시간을 기록하세요."
        )
        return

    line_end_time = datetime.now()
    line_elapsed_time = time.perf_counter() - line_start_perf

    end_text = line_end_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

    end_time_value.config(text=end_text)
    elapsed_time_value.config(text=f"{line_elapsed_time:.3f} sec")

    print(
        "LINE FINISH :",
        end_text,
        "/ ELAPSED :",
        f"{line_elapsed_time:.3f} sec"
    )


def save_arm_position():
    """물건을 내려놓은 뒤 최종 로봇팔 각도와 주행 기록을 SQLite에 저장"""
    global line_start_time, line_start_perf
    global line_end_time, line_elapsed_time

    if line_start_time is None:
        messagebox.showwarning(
            "Warning",
            "먼저 Start 버튼으로 출발 시간을 기록하세요."
        )
        return

    if line_end_time is None or line_elapsed_time is None:
        messagebox.showwarning(
            "Warning",
            "먼저 Arrival 버튼으로 도착 시간을 기록하세요."
        )
        return

    start_text = line_start_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    end_text = line_end_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

    with sqlite3.connect(DB_PATH) as conn:
        conn.execute(
            """
            INSERT INTO robot_run_log (
                base_angle,
                shoulder_angle,
                upperarm_angle,
                forearm_angle,
                robot_speed,
                start_time,
                end_time,
                elapsed_time
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                baseAngle,
                shoulderAngle,
                upperarmAngle,
                forearmAngle,
                robotSpeed,
                start_text,
                end_text,
                line_elapsed_time
            )
        )
        conn.commit()

    print(
        "DB SAVED :",
        f"Base={baseAngle}",
        f"Shoulder={shoulderAngle}",
        f"Upperarm={upperarmAngle}",
        f"Forearm={forearmAngle}",
        f"Speed={robotSpeed}",
        f"Elapsed={line_elapsed_time:.3f}"
    )

    messagebox.showinfo(
        "Saved",
        "로봇암 각도와 주행 시간이 DB에 저장되었습니다."
    )

    line_start_time = None
    line_start_perf = None
    line_end_time = None
    line_elapsed_time = None


# =========================================================
# URDF
# =========================================================

urdf_path = Path(__file__).parent / "testbot.urdf"

print("URDF :", urdf_path)

my_chain = ikpy.chain.Chain.from_urdf_file(
    str(urdf_path),
    base_elements=["base"]
)


print("URDF load OK")
print("Link count :", len(my_chain.links))


# =========================================================
# Wi-Fi 대상 표시
# =========================================================

def get_serial_ports():
    return [f"{ESP_IP}:{ESP_PORT}"]


def refresh_ports():
    ports = get_serial_ports()
    port_combo["values"] = ports

    if ports:
        port_combo.current(0)

    status_label.config(
        text="Wi-Fi target ready"
    )


# =========================================================
# ESP32 Wi-Fi 연결
# =========================================================

def connect_serial():

    global ser

    try:
        if ser is not None and ser.is_open:
            ser.close()

        ser = WifiSocketAdapter(
            ESP_IP,
            ESP_PORT
        )

        ser.open()

        status_label.config(
            text=f"Connected : {ESP_IP}:{ESP_PORT}"
        )

        connect_button.config(
            text="Connected"
        )

        print(
            "Connected :",
            ESP_IP,
            ESP_PORT
        )

    except Exception as e:

        ser = None

        status_label.config(
            text="Could not connect"
        )

        messagebox.showerror(
            "Connection Error",
            f"ESP32에 연결할 수 없습니다.\n"
            f"IP: {ESP_IP}\n"
            f"PORT: {ESP_PORT}\n\n{e}"
        )

        print(e)


# =========================================================
# 연결 해제
# =========================================================

def disconnect_serial():

    global ser

    if ser is not None:

        try:
            if ser.is_open:
                ser.close()

        except:
            pass

    ser = None

    status_label.config(
        text="Disconnected"
    )

    connect_button.config(
        text="Connect"
    )


# =========================================================
# ESP32 Wi-Fi 전송
# =========================================================

def send_to_arduino():

    global send_job

    send_job = None

    if ser is None:
        return

    if not ser.is_open:
        return

    if not realtime_var.get():
        return


    # 기존 각도 명령
    # +
    # s = speed
    # f = speed 끝
    #
    # 예:
    # a90b100c80d70es50f

    command = (
        f"a{baseAngle}"
        f"b{shoulderAngle}"
        f"c{upperarmAngle}"
        f"d{forearmAngle}"
        f"e"
        f"s{robotSpeed}"
        f"f\n"
    )

    try:

        ser.write(
            command.encode()
        )

        print(
            "SEND :",
            command.strip()
        )

    except Exception as e:

        print(
            "Wi-Fi error :",
            e
        )


# =========================================================
# 전송 너무 많이 되는 것 방지
# =========================================================

def schedule_serial_send():

    global send_job

    if send_job is not None:

        root.after_cancel(
            send_job
        )

    send_job = root.after(
        120,
        send_to_arduino
    )


# =========================================================
# 3D 업데이트
# =========================================================

def update_3d():

    # --------------------------------------
    # 실제 Servo
    # 90° = 모델 0°
    #
    # 그래서 90을 빼줌
    # --------------------------------------

    base_rad = math.radians(
        baseAngle - 90
    )

    shoulder_rad = math.radians(
        shoulderAngle - 90
    )

    upperarm_rad = math.radians(
        upperarmAngle - 90
    )

    forearm_rad = math.radians(
        forearmAngle - 90
    )


    # URDF 관절 수에 맞춰 생성
    angles = np.zeros(
        len(my_chain.links)
    )


    # testbot
    #
    # 0 = Origin
    # 1 = Base
    # 2 = Shoulder
    # 3 = Elbow
    # 4 = Wrist

    if len(angles) > 1:
        angles[1] = base_rad

    if len(angles) > 2:
        angles[2] = shoulder_rad

    if len(angles) > 3:
        angles[3] = upperarm_rad

    if len(angles) > 4:
        angles[4] = forearm_rad


    # 기존 그림 삭제
    ax.clear()


    # 로봇 그림
    my_chain.plot(
        angles,
        ax
    )


    # 그래프 범위
    ax.set_xlim(
        -0.4,
        0.4
    )

    ax.set_ylim(
        -0.4,
        0.4
    )

    ax.set_zlim(
        0,
        0.5
    )

    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")

    ax.set_title(
        f"Robot Arm 3D   Speed:{robotSpeed}"
    )


    # 보기 좋은 각도
    ax.view_init(
        elev=25,
        azim=45
    )


    canvas.draw_idle()


# =========================================================
# Servo 슬라이더 변경
# =========================================================

def slider_changed(value=None):

    global baseAngle
    global shoulderAngle
    global upperarmAngle
    global forearmAngle

    baseAngle = int(
        float(base_slider.get())
    )

    shoulderAngle = int(
        float(shoulder_slider.get())
    )

    upperarmAngle = int(
        float(upperarm_slider.get())
    )

    forearmAngle = int(
        float(forearm_slider.get())
    )


    # 숫자 표시
    base_value.config(
        text=f"{baseAngle}°"
    )

    shoulder_value.config(
        text=f"{shoulderAngle}°"
    )

    upperarm_value.config(
        text=f"{upperarmAngle}°"
    )

    forearm_value.config(
        text=f"{forearmAngle}°"
    )


    # 3D는 즉시 변경
    update_3d()


    # ESP32 Wi-Fi 전송
    schedule_serial_send()


# =========================================================
# 속도 슬라이더
# =========================================================
def speed_changed(value=None):
    global robotSpeed

    robotSpeed = int(float(speed_slider.get()))

    speed_value.config(
        text=str(robotSpeed)
    )

    update_3d()

    # 속도 변경도 ESP32에 바로 전송
    schedule_serial_send()

# =========================================================
# Home
# =========================================================

def home_position():

    base_slider.set(90)
    shoulder_slider.set(90)
    upperarm_slider.set(90)
    forearm_slider.set(90)

    slider_changed()


# =========================================================
# 프로그램 종료
# =========================================================

def close_program():

    disconnect_serial()

    root.destroy()


# =========================================================
# GUI
# =========================================================

root = tk.Tk()

root.title(
    "Robot Arm 3D Controller"
)

root.geometry(
    "1200x750"
)

root.protocol(
    "WM_DELETE_WINDOW",
    close_program
)


# =========================================================
# 왼쪽 Control
# =========================================================

control_frame = ttk.Frame(
    root
)

control_frame.pack(
    side="left",
    padx=20,
    pady=20,
    fill="y"
)


title_label = ttk.Label(
    control_frame,
    text="Robot Arm Control",
    font=("Arial", 18)
)

title_label.pack(
    pady=10
)


# =========================================================
# Serial
# =========================================================

serial_frame = ttk.LabelFrame(
    control_frame,
    text="Wi-Fi Connection",
    padding=10
)

serial_frame.pack(
    fill="x",
    pady=10
)


port_combo = ttk.Combobox(
    serial_frame,
    width=13,
    state="readonly"
)

port_combo.grid(
    row=0,
    column=0,
    padx=5,
    pady=5
)


refresh_button = ttk.Button(
    serial_frame,
    text="Refresh",
    command=refresh_ports
)

refresh_button.grid(
    row=0,
    column=1,
    padx=5
)


connect_button = ttk.Button(
    serial_frame,
    text="Connect",
    command=connect_serial
)

connect_button.grid(
    row=1,
    column=0,
    padx=5,
    pady=5
)


disconnect_button = ttk.Button(
    serial_frame,
    text="Disconnect",
    command=disconnect_serial
)

disconnect_button.grid(
    row=1,
    column=1,
    padx=5
)


# =========================================================
# Servo
# =========================================================

servo_frame = ttk.LabelFrame(
    control_frame,
    text="Servo Angles",
    padding=10
)

servo_frame.pack(
    fill="x",
    pady=10
)


# BASE

ttk.Label(
    servo_frame,
    text="Base"
).grid(
    row=0,
    column=0,
    sticky="w"
)

base_slider = ttk.Scale(
    servo_frame,
    from_=0,
    to=180,
    orient="horizontal",
    length=250
)

base_slider.set(90)

base_slider.grid(
    row=0,
    column=1,
    padx=10,
    pady=10
)

base_value = ttk.Label(
    servo_frame,
    text="90°",
    width=6
)

base_value.grid(
    row=0,
    column=2
)


# SHOULDER

ttk.Label(
    servo_frame,
    text="Shoulder"
).grid(
    row=1,
    column=0,
    sticky="w"
)

shoulder_slider = ttk.Scale(
    servo_frame,
    from_=0,
    to=180,
    orient="horizontal",
    length=250
)

shoulder_slider.set(90)

shoulder_slider.grid(
    row=1,
    column=1,
    padx=10,
    pady=10
)

shoulder_value = ttk.Label(
    servo_frame,
    text="90°",
    width=6
)

shoulder_value.grid(
    row=1,
    column=2
)


# UPPER ARM

ttk.Label(
    servo_frame,
    text="Upperarm"
).grid(
    row=2,
    column=0,
    sticky="w"
)

upperarm_slider = ttk.Scale(
    servo_frame,
    from_=0,
    to=180,
    orient="horizontal",
    length=250
)

upperarm_slider.set(90)

upperarm_slider.grid(
    row=2,
    column=1,
    padx=10,
    pady=10
)

upperarm_value = ttk.Label(
    servo_frame,
    text="90°",
    width=6
)

upperarm_value.grid(
    row=2,
    column=2
)


# FOREARM

ttk.Label(
    servo_frame,
    text="Forearm"
).grid(
    row=3,
    column=0,
    sticky="w"
)

forearm_slider = ttk.Scale(
    servo_frame,
    from_=0,
    to=180,
    orient="horizontal",
    length=250
)

forearm_slider.set(90)

forearm_slider.grid(
    row=3,
    column=1,
    padx=10,
    pady=10
)

forearm_value = ttk.Label(
    servo_frame,
    text="90°",
    width=6
)

forearm_value.grid(
    row=3,
    column=2
)


# Servo 이벤트 등록
base_slider.configure(
    command=slider_changed
)

shoulder_slider.configure(
    command=slider_changed
)

upperarm_slider.configure(
    command=slider_changed
)

forearm_slider.configure(
    command=slider_changed
)


# =========================================================
# SPEED
# =========================================================

speed_frame = ttk.LabelFrame(
    control_frame,
    text="Robot Speed",
    padding=10
)

speed_frame.pack(
    fill="x",
    pady=10
)


ttk.Label(
    speed_frame,
    text="Slow"
).grid(
    row=0,
    column=0
)


speed_slider = ttk.Scale(
    speed_frame,
    from_=1,
    to=100,
    orient="horizontal",
    length=220,
    command=speed_changed
)

speed_slider.set(50)

speed_slider.grid(
    row=0,
    column=1,
    padx=5
)


ttk.Label(
    speed_frame,
    text="Fast"
).grid(
    row=0,
    column=2
)


speed_value = ttk.Label(
    speed_frame,
    text="50",
    width=5
)

speed_value.grid(
    row=1,
    column=1
)


# =========================================================
# 실시간 Wi-Fi
# =========================================================

realtime_var = tk.BooleanVar(
    value=True
)

realtime_check = ttk.Checkbutton(
    control_frame,
    text="Real-time Wi-Fi Control",
    variable=realtime_var
)

realtime_check.pack(
    pady=10
)


# =========================================================
# [추가] 라인트레이싱 기록
# =========================================================

tracking_frame = ttk.LabelFrame(
    control_frame,
    text="Line Tracking Log",
    padding=10
)

tracking_frame.pack(
    fill="x",
    pady=10
)


start_tracking_button = ttk.Button(
    tracking_frame,
    text="Start",
    command=start_line_tracking
)

start_tracking_button.grid(
    row=0,
    column=0,
    padx=5,
    pady=5
)


finish_tracking_button = ttk.Button(
    tracking_frame,
    text="Arrival",
    command=finish_line_tracking
)

finish_tracking_button.grid(
    row=0,
    column=1,
    padx=5,
    pady=5
)


save_arm_button = ttk.Button(
    tracking_frame,
    text="Save Arm Position",
    command=save_arm_position
)

save_arm_button.grid(
    row=0,
    column=2,
    padx=5,
    pady=5
)


ttk.Label(
    tracking_frame,
    text="Start Time"
).grid(
    row=1,
    column=0,
    sticky="w",
    padx=5,
    pady=3
)

start_time_value = ttk.Label(
    tracking_frame,
    text="-"
)

start_time_value.grid(
    row=1,
    column=1,
    sticky="w",
    padx=5,
    pady=3
)


ttk.Label(
    tracking_frame,
    text="Arrival Time"
).grid(
    row=2,
    column=0,
    sticky="w",
    padx=5,
    pady=3
)

end_time_value = ttk.Label(
    tracking_frame,
    text="-"
)

end_time_value.grid(
    row=2,
    column=1,
    sticky="w",
    padx=5,
    pady=3
)


ttk.Label(
    tracking_frame,
    text="Elapsed"
).grid(
    row=3,
    column=0,
    sticky="w",
    padx=5,
    pady=3
)

elapsed_time_value = ttk.Label(
    tracking_frame,
    text="-"
)

elapsed_time_value.grid(
    row=3,
    column=1,
    sticky="w",
    padx=5,
    pady=3
)


# =========================================================
# 버튼
# =========================================================

button_frame = ttk.Frame(
    control_frame
)

button_frame.pack(
    pady=10
)


home_button = ttk.Button(
    button_frame,
    text="Home 90°",
    command=home_position
)

home_button.grid(
    row=0,
    column=0,
    padx=5
)


# =========================================================
# 상태
# =========================================================

status_label = ttk.Label(
    control_frame,
    text="Not Connected"
)

status_label.pack(
    pady=15
)


# =========================================================
# 오른쪽 3D
# =========================================================

plot_frame = ttk.Frame(
    root
)

plot_frame.pack(
    side="right",
    padx=20,
    pady=20,
    fill="both",
    expand=True
)


fig = Figure(
    figsize=(7, 7),
    dpi=100
)


ax = fig.add_subplot(
    111,
    projection="3d"
)


canvas = FigureCanvasTkAgg(
    fig,
    master=plot_frame
)

canvas.get_tk_widget().pack(
    fill="both",
    expand=True
)


# =========================================================
# 초기 실행
# =========================================================

init_db()

refresh_ports()

update_3d()

root.mainloop()
