#!/usr/bin/env python3
"""Desktop control and sensor viewer for Tarkbot, over SSH or on the board."""
# ======================================================================
# 模块总体说明：
#   本文件是 Windows 桌面端主程序（Tkinter），负责三件事：
#   1) 提供图形界面：WASD 遥控、雷达/地图显示、建图按钮、自动导航按钮；
#   2) 通过 SSH（子进程 ssh.exe）连接小车板子上的 bridge.py，
#      用 JSON Lines（每行 'CARAPP ' + JSON）收发指令与状态；
#   3) 在内存中维护小车状态机（连接、遥控、建图、自动导航、停车原因诊断）。
# 设计要点：
#   - 主线程只做界面绘制和事件处理；SSH 读写放在守护线程，
#     线程间通过 self.inbox（有界队列）传递消息，避免阻塞界面；
#   - 指令由 SSH 写入线程发送，界面线程只提交请求；
#   - 安全上：松手/失焦/按 R/断线都会发零速度；自动模式有板端心跳看门狗。
# ======================================================================
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import ctypes
import ipaddress
import io
import json
import logging
from logging.handlers import RotatingFileHandler
import math
import os
import queue
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
import zlib
from tkinter import messagebox, simpledialog, ttk

from PIL import Image, ImageChops, ImageDraw, ImageTk
from region_editor import simplify_stroke, validate_polygon
from ssh_output import SSHOutput
from map_store import MAP_DIR as LOCAL_MAP_DIR, REGION_DIR as LOCAL_REGION_DIR

RESAMPLING = getattr(Image, 'Resampling', Image)

try:
    import psutil
except ImportError:
    psutil = None


# 蓝色 50–900 色阶沿用原界面的明暗层级；状态反馈仍用绿/黄/红。
SKY_50 = '#F2F6FC'
SKY_100 = '#E3ECF8'
SKY_200 = '#C9DDF2'
SKY_300 = '#AAC9E8'
SKY_400 = '#83ADD8'
SKY_500 = '#5E92C5'
SKY_600 = '#3F74A8'
SKY_700 = '#315D8B'
SKY_800 = '#24476D'
SKY_900 = '#18314F'
BACKGROUND = SKY_50
PANEL = SKY_100
PANEL_DARK = SKY_50
BORDER = SKY_200
SECONDARY = SKY_400
DISABLED_BG = SKY_100
TEXT = SKY_800
MUTED = SKY_700
ACCENT = '#297E61'
BLUE = SKY_600
BLUE_HOVER = SKY_700
MAP_BLUE = '#397CBD'
AMBER = '#9B6B34'
RED = '#BA514D'
RED_HOVER = '#9E3E3B'
UI_FONT = 'Microsoft YaHei UI' if sys.platform == 'win32' else 'Noto Sans CJK SC'
BUTTON_FONT = (UI_FONT, 10, 'bold')
SECTION_FONT = (UI_FONT, 14, 'bold')
PAGE_FONT = (UI_FONT, 21, 'bold')
# 有效的遥控按键集合：只有 w/a/s/d 参与运动指令。
KEYS = {'w', 'a', 's', 'd'}
# 小车在公司三张 Wi-Fi 下会拿到不同地址（顺序对应 ExampleWiFi、ExampleLabWiFi、
# XIASHUKEJI，最后是手机热点 1）。连接时先并排 ping 这些 IP，通的优先连；
# tarkbot.local 作为 mDNS 兜底排在最后。
ROBOT_IPS = ('192.0.2.120', '198.51.100.42', '203.0.113.43', '192.0.2.12')
ROBOT_HOST_NAME = 'tarkbot.local'
KNOWN_HOSTS = ROBOT_IPS + (ROBOT_HOST_NAME,)
ROBOT_HOST_KEY_ALIAS = '192.0.2.120'
ROBOT_USER = 'xtark'
ROBOT_SSH_KEY = 'tarkbot_ed25519'
ROBOT_DEFAULT_HOST = ROBOT_HOST_NAME
ORIN_PROFILE = os.environ.get('TARKBOT_PROFILE') == 'orin'
if ORIN_PROFILE:
    ROBOT_USER = os.environ.get('TARKBOT_ORIN_USER', 'orin')
    if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]*', ROBOT_USER) is None:
        raise ValueError('TARKBOT_ORIN_USER must be a valid Linux username')
    ROBOT_SSH_KEY = os.environ.get('TARKBOT_ORIN_SSH_KEY', 'tarkbot_orin_ed25519')
    ROBOT_HOST_NAME = os.environ.get('TARKBOT_ORIN_HOST', '192.0.2.104')
    ROBOT_IPS = (ROBOT_HOST_NAME,)
    KNOWN_HOSTS = ROBOT_IPS
    ROBOT_HOST_KEY_ALIAS = os.environ.get('TARKBOT_ORIN_HOST_KEY_ALIAS', 'tarkbot-orin')
    ROBOT_DEFAULT_HOST = ROBOT_HOST_NAME
# 停车原因中英文对照表：key 是板端上报的 stop_code，
# value 是 (中文标题, 给操作员的处置建议)，用于界面「停车原因」面板。
STOP_LABELS = {
    'USER_PAUSED': ('人工暂停', '点“继续”后，从 AMCL 当前车位重新规划。'),
    'NETWORK_LOST': ('网络中断', '小车端保持停车；网络恢复后重新检查定位和传感器。'),
    'LOCALIZATION_UNCERTAIN': ('定位未就绪', '保持停车；AMCL 会在原地用激光持续修正位姿，稳定后自动继续，无需手动操作。'),
    'LOCALIZATION_RECOVERY_FAILED': ('定位未收敛', '保持停车；AMCL 位姿一直不稳定时，退出自动模式后重新点「全屋扫描预览」。'),
    'LOCALIZATION_ROTATION_UNSAFE': ('定位旋转区域不安全', '保持停车；清空车身周围并重新检查。'),
    'MAP_OBSTACLE': ('前方有障碍', '地图里车头正前方有障碍（可能是旧家具或定位偏差）；移开后自动继续。'),
    'CHICKEN_CLEARING': ('确认相机画面无遮挡', '确认画面持续无遮挡后，继续绕行或原路线。'),
    'CHICKEN_CAMERA_STALE': ('相机画面无效或中断', '保持停车；相机恢复并确认无遮挡后自动继续。'),
    'ROUTE_REPLANNING': ('从当前车位重新规划', '保持停车；新路线核对通过后自动继续。'),
    'NO_SAFE_ROUTE': ('没有安全路线', '保持停车；检查地图、障碍和终点。'),
    'SENSOR_STALE': ('传感器异常', '保持停车；等待雷达和底盘数据恢复。'),
    'ODOMETRY_STALE': ('底盘里程计无数据', '保持停车；检查底盘控制板供电和串口连接。'),
    'GOAL_REACHED': ('路线终点已到达', '任务完成。'),
    'NAVIGATOR_UNAVAILABLE': ('导航节点不可用', '保持停车；检查自动模式节点。'),
    'READY_NO_GOAL': ('尚无行驶目标', '选好扫描地图后点「全屋扫描预览」。'),
}
# 定位恢复失败原因的补充说明：把板端的英文 detail 码翻译成中文提示。
# 当 recover 失败且定位不可靠时，用它替换通用的处置建议。
RECOVERY_DETAILS = {
    'ROTATION_SPACE_OCCUPIED': '车身旋转范围内发现障碍。',
    'ROTATION_SPACE_UNOBSERVED': '雷达有未观测方向，无法确认整圈净空。',
    'SCAN_NOT_FULL_CIRCLE': '雷达没有提供完整的 360° 扫描。',
    'SCAN_INVALID': '雷达扫描数据无效。',
    'One turn completed without reliable localization':
        '已转完一圈，定位仍未就绪；请退出自动模式后重新点「全屋扫描预览」。',
    'Robot did not rotate as expected': '转动时里程计未检测到车身转动。',
    'Odometry rotated in the wrong direction': '里程计检测到反向转动。',
    'Scan or odometry is not fresh': '雷达或底盘里程计数据已过期。',
}


# 把当前按住的按键集合换算成 (线速度, 角速度)。
# 规则：W/S 决定前进/后退，A/D 决定左转/右转；
# 前后或左右同时按下时互相抵消（返回 0），但前进+转向可以同时成立（边走边转）。
# 注意：这里算出的速度还会被板端 bridge.py 再钳制一次（双端限速）。
def desired_velocity(keys, linear_speed=0.05, turn_speed=0.30, reverse_speed=0.03):
    linear = 0.0
    angular = 0.0
    if 'w' in keys and 's' not in keys:
        linear = linear_speed
    elif 's' in keys and 'w' not in keys:
        linear = -reverse_speed
    if 'a' in keys and 'd' not in keys:
        angular = turn_speed
    elif 'd' in keys and 'a' not in keys:
        angular = -turn_speed
    return linear, angular


# 选取本机局域网 IP 作为 SSH 源地址，
# 防止 WSL/虚拟网卡等隧道接管到小车的 SSH 连接（能 ping 通却连不上的常见原因）。
# 依次寻找 192.168.* / 10.* / 172.* 私网段地址，找不到返回 None。
def local_wifi_interface():
    """Return the active Wi-Fi IPv4 interface, excluding virtual adapters."""
    if psutil is not None:
        stats = psutil.net_if_stats()
        for name, addresses in psutil.net_if_addrs().items():
            if name.lower() not in ('wlan', 'wi-fi', 'wifi') and \
                    'wireless' not in name.lower():
                continue
            if not stats.get(name) or not stats[name].isup:
                continue
            for entry in addresses:
                if entry.family == socket.AF_INET and entry.netmask:
                    try:
                        interface = ipaddress.ip_interface(
                            entry.address + '/' + entry.netmask)
                    except ValueError:
                        continue
                    if interface.ip.is_private:
                        return interface
    return None


def local_wifi_address():
    """Bind SSH to the actual Wi-Fi address, not a VPN/virtual adapter."""
    interface = local_wifi_interface()
    if interface is not None:
        return str(interface.ip)
    try:
        addresses = socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        return None
    for prefix in ('192.168.', '10.', '172.'):
        for address in addresses:
            if address.startswith(prefix):
                return address
    return None


def ssh_banner(address):
    """Cheap prefilter before authenticating a candidate hotspot device."""
    try:
        with socket.create_connection((address, 22), timeout=.8) as stream:
            stream.settimeout(.8)
            return stream.recv(80).startswith(b'SSH-')
    except (OSError, TimeoutError):
        return False


def ping_address(address, timeout=.9, source=None):
    """Single ICMP echo; used to rank the known robot addresses.

    source 必须绑定到真实 Wi-Fi 网卡地址：本机装有代理软件时会多出一张
    198.18.x.x 的 TUN 网卡，它会把不存在的地址“伪装成能通”，
    从而把死地址排到最前面。
    """
    if not address or address.endswith('.local'):
        return False
    flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
    command = ['ping', '-n', '1', '-w', str(int(timeout * 1000))]
    if source:
        command += ['-S', source]
    command.append(address)
    try:
        result = subprocess.run(
            command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            timeout=timeout + 1.5, creationflags=flags)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0


def wifi_ssh_candidates():
    """Find SSH servers only on the current Wi-Fi subnet (max 254 hosts)."""
    interface = local_wifi_interface()
    if interface is None or interface.network.num_addresses > 256:
        return []
    addresses = [str(host) for host in interface.network.hosts()
                 if host != interface.ip]
    if not addresses:
        return []
    with ThreadPoolExecutor(max_workers=min(32, len(addresses))) as pool:
        return [host for host, valid in zip(addresses, pool.map(ssh_banner, addresses))
                if valid]


# 生成 SSH 连接候选地址列表（与上午版本一致）：
# 已知地址/默认名 → 按固定顺序试全部已知地址，最后兜底 tarkbot.local；
# 手填的自定义地址 → 只试它自己；而它若是上次自动发现的新地址，
# 下次再连时仍会把已知地址排在前面，避免“车换网段后按旧 IP 干等”。
def connection_candidates(host, last_discovered_host=None):
    if host in KNOWN_HOSTS or not host:
        return list(KNOWN_HOSTS)
    if last_discovered_host and host == last_discovered_host:
        return [*ROBOT_IPS, host, ROBOT_HOST_NAME]
    return [host]


class HoverButton(tk.Button):
    """Native button behavior with a rounded, resize-aware background."""

    def __init__(self, parent, hover_bg, role_bg, **kwargs):
        self._hover_bg = hover_bg
        self._role_bg = role_bg
        self._normal_bg = kwargs.pop('bg', role_bg)
        self._role_fg = kwargs.get('fg', TEXT)
        self._semantic_state = kwargs.pop('state', 'normal')
        self._user_command = kwargs.pop('command', None)
        if self._semantic_state == 'disabled':
            kwargs['fg'] = SKY_600
        self._hovered = False
        self._button_border = BORDER
        red, green, blue = parent.winfo_rgb(parent['bg'])
        self._parent_bg = '#%02x%02x%02x' % (red >> 8, green >> 8, blue >> 8)
        padding_x = kwargs.pop('padx', 14)
        padding_y = kwargs.pop('pady', 9)
        requested_chars = kwargs.pop('width', 0)
        font = tkfont.Font(root=parent, font=kwargs.get('font'))
        lines = kwargs.get('text', '').split('\n')
        text_width = max(font.measure(line) for line in lines)
        min_width = font.measure('M') * requested_chars if requested_chars else 0
        natural_width = max(text_width, min_width) + 2 * padding_x
        natural_height = font.metrics('linespace') * len(lines) + 2 * padding_y
        kwargs.update(width=natural_width, height=natural_height,
                      bg=parent['bg'], activebackground=parent['bg'],
                      relief='flat', bd=0, highlightthickness=0,
                      compound='center', command=self._invoke_command,
                      takefocus=0 if self._semantic_state == 'disabled' else 1,
                      cursor='arrow' if self._semantic_state == 'disabled'
                             else 'hand2')
        self._button_image = ImageTk.PhotoImage(
            Image.new('RGB', (natural_width, natural_height), self._parent_bg),
            master=parent)
        super().__init__(parent, image=self._button_image, **kwargs)
        self.bind('<Configure>', self._paint)
        self.bind('<Enter>', self._on_enter)
        self.bind('<Leave>', self._on_leave)
        self.bind('<ButtonPress-1>', self._guard_disabled)
        self.bind('<KeyPress-space>', self._guard_disabled)
        self._paint()

    def configure(self, cnf=None, **kwargs):
        if 'state' in kwargs:
            self._semantic_state = kwargs.pop('state')
            kwargs['takefocus'] = 0 if self._semantic_state == 'disabled' else 1
            kwargs['cursor'] = 'arrow' if self._semantic_state == 'disabled' else 'hand2'
            if 'bg' not in kwargs and 'background' not in kwargs:
                kwargs['bg'] = DISABLED_BG if self._semantic_state == 'disabled' \
                    else self._role_bg
            if self._semantic_state == 'disabled':
                kwargs['fg'] = SKY_600
            elif 'fg' not in kwargs:
                kwargs['fg'] = self._role_fg
        if 'bg' in kwargs or 'background' in kwargs:
            self._normal_bg = kwargs.pop('bg', kwargs.pop('background', None))
        result = super().configure(cnf, **kwargs)
        if cnf is not None or kwargs:
            self._paint()
        return result

    config = configure

    def __getitem__(self, key):
        if key == 'state':
            return self._semantic_state
        return super().__getitem__(key)

    def cget(self, key):
        return self[key]

    def _invoke_command(self):
        if self._semantic_state == 'normal' and self._user_command is not None:
            return self._user_command()

    def _guard_disabled(self, _event):
        if self._semantic_state == 'disabled':
            return 'break'

    def invoke(self):
        return self._invoke_command()

    def _on_enter(self, _event):
        if self['state'] == 'normal':
            self._hovered = True
            self._paint()

    def _on_leave(self, _event):
        self._hovered = False
        self._paint()

    def _paint(self, _event=None):
        width, height = self.winfo_width(), self.winfo_height()
        if width < 2 or height < 2:
            return
        fill = self._hover_bg if self._hovered and self['state'] == 'normal' \
            else self._normal_bg
        image = Image.new('RGB', (width, height), self._parent_bg)
        draw = ImageDraw.Draw(image)
        bounds = (0, 0, width - 1, height - 1)
        if hasattr(draw, 'rounded_rectangle'):
            draw.rounded_rectangle(bounds, radius=8, fill=fill,
                                   outline=self._button_border, width=1)
        else:
            # Ubuntu 20.04 ships Pillow 7, which lacks rounded_rectangle.
            draw.rectangle(bounds, fill=fill, outline=self._button_border)
        self._button_image = ImageTk.PhotoImage(image, master=self)
        tk.Button.configure(self, image=self._button_image)


class SpeedSlider(tk.Canvas):
    """Compact slider with a continuous track and discrete speed steps."""

    def __init__(self, parent, variable, minimum, maximum, increment, on_change):
        super().__init__(parent, bg=PANEL, height=26, highlightthickness=0,
                         cursor='hand2', takefocus=1)
        self.variable = variable
        self.minimum = minimum
        self.maximum = maximum
        self.increment = increment
        self.on_change = on_change
        self.bind('<Configure>', lambda _event: self.redraw())
        self.bind('<ButtonPress-1>', self._on_pointer)
        self.bind('<B1-Motion>', self._on_pointer)
        self.bind('<Left>', lambda _event: self._nudge(-1))
        self.bind('<Right>', lambda _event: self._nudge(1))
        self.variable.trace_add('write', lambda *_: self.redraw())

    def _nudge(self, direction):
        self._set_value(self.variable.get() + direction * self.increment)
        return 'break'

    def _on_pointer(self, event):
        self.focus_set()
        width = max(self.winfo_width(), 30)
        fraction = max(0.0, min(1.0, (event.x-11)/(width-22)))
        self._set_value(self.minimum + fraction*(self.maximum-self.minimum))

    def _set_value(self, value):
        snapped = self.minimum + round((value-self.minimum)/self.increment)*self.increment
        snapped = round(max(self.minimum, min(self.maximum, snapped)), 2)
        if abs(self.variable.get()-snapped) > 1e-6:
            self.variable.set(snapped)
            self.on_change(snapped)

    def redraw(self):
        self.delete('all')
        width = max(self.winfo_width(), 30)
        center_y = 13
        x0, x1 = 11, width-11
        fraction = (self.variable.get()-self.minimum)/(self.maximum-self.minimum)
        knob_x = x0 + max(0.0, min(1.0, fraction))*(x1-x0)
        self.create_line(x0, center_y, x1, center_y,
                         fill=SKY_200, width=6, capstyle='round')
        self.create_line(x0, center_y, knob_x, center_y,
                         fill=BLUE, width=6, capstyle='round')
        self.create_oval(knob_x-8, center_y-8, knob_x+8, center_y+8,
                         fill=PANEL_DARK, outline=BLUE, width=2)


# Dashboard：整个控制台的核心类，持有全部状态、界面与连接逻辑。
class Dashboard:
# 构造函数：初始化所有状态变量、搭建界面、绑定事件、启动两个 100ms 周期任务。
    def __init__(self, root, local=False):
        self.root = root
        self.local = local
        self.compact = local and root.winfo_screenwidth() < 1080
        self.region_dir = (LOCAL_REGION_DIR if local else
                           os.path.join(os.path.dirname(__file__), 'patrol_integration'))
        self.last_radar_draw = 0.
# 连接日志：写入 %LOCALAPPDATA%\TarkbotDashboard\connection.log，
# 采用 RotatingFileHandler 滚动（单文件 500KB，保留 2 份），便于事后排查连接问题。
        self.connection_logger = logging.getLogger('tarkbot.dashboard')
        if not self.connection_logger.handlers:
            log_dir = os.path.join(os.environ.get('LOCALAPPDATA', os.path.expanduser('~')),
                                   'TarkbotDashboard')
            os.makedirs(log_dir, exist_ok=True)
            handler = RotatingFileHandler(os.path.join(log_dir, 'connection.log'),
                                          maxBytes=512000, backupCount=2,
                                          encoding='utf-8')
            handler.setFormatter(logging.Formatter('%(asctime)s %(message)s'))
            self.connection_logger.addHandler(handler)
            self.connection_logger.setLevel(logging.INFO)
        self.last_hello_at = None
        self.control_busy = False
        self.root.title('夏树科技 · 全屋覆盖控制台' + ('（车载）' if local else ''))
        self.root.configure(bg=BACKGROUND)
        if local:
            width = min(1280, root.winfo_screenwidth()-16)
            height = min(790, root.winfo_screenheight()-60)
            self.root.geometry('%dx%d' % (width, height))
            self.root.minsize(min(1060, width), min(680, height))
        else:
            self.root.geometry('1280x790')
            self.root.minsize(1060, 680)
# ---- 连接相关状态 ----
# process 是 SSH 子进程；generation 是连接代次号，
# 每次重连 +1，用于丢弃旧连接的迟到消息（防止旧线程消息污染新连接）。
        self.process = None
        self.ssh_output = None
        self.map_view_pending = None
        self.generation = 0
        self.connecting = False
        self.reconnect_job = None
        self.reconnect_delay_ms = 5000
        self.last_discovered_host = None
        self.host_key_alias = None
# ---- 线程通信 ----
# inbox 是线程安全的有界队列(60)：SSH 读取线程把消息放进来，
# pump() 在主线程里取出来处理；满时丢弃最旧的一条，保证界面不被积压拖垮。
# pressed/mouse_key/release_jobs 分别记录键盘按键、鼠标按住的键、松键延迟任务。
        self.inbox = queue.Queue(maxsize=60)
        self.pressed = set()
        self.mouse_key = None
        self.release_jobs = {}
        self.connected = False
        self.control_ready = False
# ---- 自动导航相关状态 ----
# auto_mode 是否处于自动模式；auto_busy 是否正在执行耗时的自动操作；
# auto_gate_ready/reason 是板端安全链路（雷达/定位/避障门）的健康状态；
# auto_motion_mode/auto_output 是板端上报的运动状态和最终速度输出。
# amcl_pose/amcl_received_at 是 AMCL 定位结果及接收时间。
# mission_data/actuator_data/recovery_data 缓存三类板端状态报文。
# odom_age 是底盘里程计数据年龄，用于判断底盘是否失联。
# pending_navigation 暂存「先规划预览、核对成功后再提交目标」的待办任务。
        self.auto_mode = False
        self.scan_reconnect_pending = False
        self.auto_busy = False
        self.auto_busy_since = 0.0   # auto_busy 置位时间，用于超时兜底解锁
        self.auto_gate_ready = False
        self.auto_gate_reason = '等待安全链路'
        self.auto_map_state = None
        self.checked_map_pose = None
        self.checked_map_pose_at = 0.
        self.checked_map_name = None
        self.use_checked_map_pose = False
        self.auto_motion_mode = 'STOP'
        self.auto_output = [0.0, 0.0, 0.0]
        self.amcl_pose = None
        self.amcl_received_at = 0.0
        self.mission_data = {}
        self.actuator_data = {}
        self.actuator_received_at = None
        self.recovery_data = {}
        self.nav_data = {}
        self.depth_data = {}
        self.odom_age = None
        self.pending_navigation = None
        self.preview_serial = 0
        self.last_loc_render = 0.0
        self.initial_pose_sent = False
        # 板端在「启动自动模式」后会用激光-地图一致性校验 AMCL 位姿；
        # 校验没过之前不许锁起点、不许起步（默认 True 是为了兼容旧板端）。
        self.localisation_ok = True
        self.localisation_failed = False
        self.localisation_fit = None
        self.last_connection_error = ''
# ---- 传感器与显示状态 ----
# points 是雷达点云（forward,left 坐标）；range_m 是雷达显示量程；
# map_running 表示建图是否进行中；map_window 是地图预览弹窗。
# saved_* 系列记录已保存地图的信息与用户在地图上点的起点/终点/规划路线；
# route_* / live_* / lane_segments 用于路径与覆盖预览画布。
        self.points = []
        self.range_m = 5.0
        self.camera_frame = None
        self.camera_image = None
        self.camera_request = None
        self.camera_off = False
        self.map_running = False
        self.pending_map_save = False
        self.pending_inline_map_name = None
        self.map_window = None
        self.map_image = None
        self.saved_image = None
        self.saved_map_info = None
        self.saved_plan_start = None
        self.saved_plan_goal = None
        self.saved_plan_path = []
        self.coverage_data = {}       # 全屋扫描进度状态
        self.offline_pending = None
        self.offline_requested_at = 0.
        self.saved_scan = None
        self.checkpoint_requested_at = 0.0
        self.yaw_data = {}            # 方向校准状态
        self.home_locked = False      # AMCL 车位已锁定为扫描起点
        self.preview_pending = None   # 一键预览的异步链状态
        self.route_map = None
        self.route_meta = None
        self.live_map = None
        self.live_map_photo = None
        self.live_robot = None
        self.map_meta = None
        self.route_points = []
        self.route_obstacle_points = []
        self.route_obstacles_at = None
        self.lane_segments = []
        self.route_target = None
        self.coverage_route = []       # 全屋扫描完整弓字路线(含末尾 home)
        self.coverage_entry_path = []
        self.coverage_return_path = []
        self.coverage_entry_point = None
        self.scan_polygon = []         # 地图专属扫描边界；不改保存的地图
        self.scan_draft = []           # 鼠标画笔的临时边界（地图坐标）
        self.scan_stroke = []          # 拖动期间的画布像素
        self.scan_drawing = False
        self.scan_brush_mode = False
        self.scan_uploading = False
        self.coverage_home_point = None  # 全屋扫描起点=终点(闭环)标记
        self.view_mode = 'radar'
        self.scan_count = 0
        self.live_map_text = '实时地图：等待开始建图'
# ---- Tkinter 变量（StringVar/DoubleVar/BooleanVar）----
# 界面控件与这些变量绑定，变量变化会自动刷新对应 Label；
# 各 Label 的初始文案写在这里，连接后由 pump() 收到的状态覆盖。
        self.live_map_status = tk.StringVar(value=self.live_map_text)
        self.host = tk.StringVar(value=ROBOT_DEFAULT_HOST)
        self.status_text = tk.StringVar(value='未连接')
        self.detail_text = tk.StringVar(value='点击“连接本机”以启动雷达和底盘' if local
                                        else '点击“连接小车”以启动雷达和底盘')
        self.scan_text = tk.StringVar(value='雷达：等待连接')
        self.camera_text = tk.StringVar(value='摄像头：连接小车后可手动启用')
        self.map_text = tk.StringVar(value='地图：连接小车后可以查看或开始建图')
        # 默认留空，等 map_list 回来后自动选 room 图。
        # hector_test 是旧图，坐标帧与 AMCL 当前使用的 room 图不同，
        # 用它显示会把 AMCL 车位画到地图外。
        self.map_choice = tk.StringVar(value='')
        self.start_point_text = tk.StringVar(value='起点由 AMCL 确定；手点仅供对照')
        self.wifi_text = tk.StringVar(value=('连接方式：车载本机' if local else
                                            '小车 Wi-Fi：连接后读取'))
        self.keyboard_text = tk.StringVar(value=('键盘遥控：点击“激活键盘”' if local else
            '键盘遥控：点击“激活键盘”或在 IP 框按 Enter'))
        self.loc_text = tk.StringVar(value='AMCL：巡航系统未启动')
        self.stop_reason_text = tk.StringVar(value='停车原因：等待连接')
        self.stop_action_text = tk.StringVar(value='连接小车后显示状态')
        self.route_text = tk.StringVar(value='A*：等待规划路线')
        self.cover_text = tk.StringVar(value='全屋覆盖：等待工作行')
        self.auto_text = tk.StringVar(value='巡航：旧地图可用于路线预览；自动行驶仍需验证安全链路')
        self.motion_text = tk.StringVar(value='已停车')
# 速度滑块初值：前进 0.05 m/s、后退 0.03 m/s、转向 0.30 rad/s，
# 与板端默认值一致；initial_heading 是地图点选时的车头朝向。
        self.linear_speed = tk.DoubleVar(value=0.05)
        self.reverse_speed = tk.DoubleVar(value=0.03)
        self.turn_speed = tk.DoubleVar(value=0.30)
        self.initial_heading = tk.DoubleVar(value=0.0)
        self.floor_clear = tk.BooleanVar(value=False)
        self.speed_text = tk.StringVar(value='前进 0.05 m/s · 后退 0.03 m/s · 转向 0.30 rad/s')
        self.slider_ready = False
# 依次：搭建界面、禁用中文输入法、标记滑块就绪、
# 绑定键盘/焦点/关窗事件、启动 pump(50ms) 与 command_tick(100ms) 两个周期任务。
        self.build_ui_long()
        self.disable_control_ime()
        self.slider_ready = True
# 全局绑定按键按下/释放、关闭窗口事件。
# 不再绑定窗口失焦急停：切出去看一眼地图/日志就会把自动扫描按停，
# 这正是"没人按暂停却卡在 1/27"的原因。自动模式下由板端看门狗兜底。
        self.root.bind_all('<KeyPress>', self.on_key_press)
        self.root.bind_all('<KeyRelease>', self.on_key_release)
        if self.local:
            self.root.bind('<FocusOut>', lambda _event: self.root.after_idle(
                self.release_local_keys), add='+')
# 点窗口里地址栏以外的任何地方，焦点就交回遥控区，避免地址栏“吃键”。
        self.root.bind_all('<ButtonPress-1>', self.on_pointer_release_focus, add='+')
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)
# 两个定时循环：pump 处理收到的消息，command_tick 周期发指令/心跳。
        self.root.after(100, self.pump)
        self.root.after(100, self.command_tick)

# 统一的标签控件工厂：用微软雅黑字体，颜色取父容器背景。
    def label(self, parent, text, size=11, color=TEXT, bold=False, **kwargs):
        font = (UI_FONT, size, 'bold' if bold else 'normal')
        return tk.Label(parent, text=text, font=font, fg=color,
                        bg=parent['bg'], **kwargs)

    def heading(self, parent, text, color=TEXT):
        return tk.Label(parent, text=text, font=SECTION_FONT, fg=color,
                        bg=parent['bg'])

    def card(self, parent, padx=16, pady=14):
        return tk.Frame(parent, bg=PANEL, padx=padx, pady=pady,
                        highlightbackground=BORDER, highlightthickness=1)

    def ui_button(self, parent, text, command, role='secondary', **kwargs):
        palette = {
            'primary': (BLUE, '#FFFFFF', BLUE_HOVER),
            'danger': (RED, '#FFFFFF', RED_HOVER),
            'secondary': (SECONDARY, SKY_900, SKY_300),
        }
        bg, fg, hover = palette[role]
        if kwargs.get('state') == 'disabled':
            bg = DISABLED_BG
        kwargs.pop('font', None)
        padx = kwargs.pop('padx', 14)
        pady = kwargs.pop('pady', 9)
        return HoverButton(parent, hover_bg=hover, role_bg=palette[role][0],
                         text=text, command=command, bg=bg, fg=fg,
                         activebackground=hover, activeforeground=fg,
                         relief='flat', bd=0, highlightthickness=1,
                         highlightbackground=BORDER, highlightcolor=BORDER,
                         disabledforeground=SKY_600,
                         cursor='hand2', font=BUTTON_FONT,
                         padx=padx, pady=pady, **kwargs)

    def refresh_status_color(self):
        status = self.status_text.get()
        if any(word in status for word in ('断开', '失败', '未连接')):
            color = RED
        elif any(word in status for word in ('连接中', '查找', '启动')):
            color = AMBER
        else:
            color = ACCENT
        self.status_label.configure(fg=color)

# 判断 AMCL 定位是否当前可信：
# 必须刚收到数据(2s 内)、时间戳新鲜、位置/朝向不确定度低于阈值、坐标均为有限值。
# 这个判断被多处复用（解锁按钮、允许开始路线、界面标蓝/标红）。
    def amcl_ready(self):
        pose = self.amcl_pose
        return bool(getattr(self, 'localisation_ok', True) and
                    pose and self.amcl_received_at and
                    time.monotonic()-self.amcl_received_at <= 2.0 and
                    -.2 <= pose.get('stamp_age', 99) <= 1.5 and
                    pose.get('sigma_xy', 99) <= .20 and
                    pose.get('sigma_yaw', 99) <= .35 and
                    all(math.isfinite(pose.get(key, float('nan')))
                        for key in ('x', 'y', 'yaw')))

    def route_display_pose(self):
        if getattr(self, 'use_checked_map_pose', False) and self.auto_mode:
            displayed_map = self.saved_map_info['name'] if self.saved_map_info else None
            return self.checked_map_pose if displayed_map == self.checked_map_name else None
        if self.amcl_pose and time.monotonic()-self.amcl_received_at <= 2.:
            return tuple(self.amcl_pose[key] for key in ('x','y','yaw'))
        return None

    def displayed_pose_is_stale(self):
        return (self.auto_mode and getattr(self, 'use_checked_map_pose', False) and
                self.checked_map_pose is not None and
                (self.auto_map_state != 'READY' or
                 time.monotonic()-self.checked_map_pose_at > 2.))

    def clear_checked_map_pose(self):
        self.checked_map_pose = None
        self.checked_map_pose_at = 0.
        self.checked_map_name = None

# 刷新「AMCL 定位」卡片文字：显示坐标、车头角度、两项不确定度、数据年龄与可信度。
    def refresh_localization(self):
        if self.displayed_pose_is_stale():
            x, y, yaw = self.checked_map_pose
            self.loc_text.set('AMCL：实时定位待确认 · 上次确认 (%.2f, %.2f) m · 车头 %.0f° · %.0f 秒前' %
                              (x, y, math.degrees(yaw), time.monotonic()-self.checked_map_pose_at))
            return
        pose = self.amcl_pose
        fit = self.localisation_fit
        fit_text = ''
        if fit:
            ratio = fit.get('ok', fit.get('hit'))
            if ratio is not None:
                fit_text = ' · 激光与地图吻合 %d%%' % round(100*ratio)
        if pose is None:
            self.loc_text.set('AMCL：尚无位置' + fit_text)
        else:
            age = time.monotonic()-self.amcl_received_at
            if not self.localisation_ok:
                quality = '定位与地图不符，禁止起步（板端会重新定位）'
            elif self.amcl_ready():
                quality = '定位可信'
            elif (self.auto_mode and self.auto_gate_ready and
                  any(abs(float(v)) > .001 for v in self.auto_output)):
                # 门控已改成"协方差大也不停车、只用雷达低速走"，AMCL 边跑边
                # 收敛。这里必须如实说"行进中修正"，否则看着像停车校准。
                quality = '定位在行进中修正（仅雷达保护）'
            else:
                quality = '定位未就绪/数据过期'
            self.loc_text.set('AMCL：%s · 位置 (%.2f, %.2f) m · 车头 %.0f° · 位置不确定度 %.2f m · '
                              '朝向不确定度 %.2f rad · 数据 %.1f s · %s%s' %
                              ('AMCL 位姿可信' if self.amcl_ready() else '正在定位',
                               pose['x'], pose['y'], math.degrees(pose['yaw']),
                               pose['sigma_xy'], pose['sigma_yaw'], age, quality, fit_text))

# 刷新「停车原因」面板：根据连接状态、手动/自动模式、里程计、定位、
# 任务状态、看门狗 reason 等，推断出一个 stop_code，再翻译成中文原因+处置建议。
# 自动模式下会综合：断链->NETWORK_LOST、里程计过期->ODOMETRY_STALE、
# 定位不可靠->LOCALIZATION_UNCERTAIN、避障制动->ROUTE_OBSTACLE_WAIT 等。
    def refresh_stop_reason(self):
        if (self.coverage_data.get('phase') == 'FAILED' and
                self.coverage_data.get('failure_stop_requested') and self.auto_mode):
            self.stop_reason_text.set('底盘停车确认')
            if (not self.connected or self.actuator_received_at is None or
                    time.monotonic() - self.actuator_received_at > .5):
                detail = '底盘状态已过期或未收到，暂无法确认停车。'
            elif not self.actuator_data.get('odom_fresh'):
                detail = '底盘里程计无有效数据，暂无法确认停车。'
            elif (self.mission_data.get('stop_code') == 'SCAN_FAILED' and
                  self.actuator_data.get('stationary')):
                detail = '已取消旧目标，底盘反馈确认已停稳。'
            else:
                detail = '已请求停车，正在等待底盘停稳反馈。'
            self.stop_action_text.set(detail)
            return
        if not self.connected:
            if self.auto_mode:
                code = 'NETWORK_LOST'
            else:
                self.stop_reason_text.set('未连接小车')
                self.stop_action_text.set('连接后显示具体停车或运行原因。')
                return
        elif not self.auto_mode:
            if self.odom_age is None or self.odom_age > 1.0:
                self.stop_reason_text.set('停车原因：底盘里程计无数据')
                self.stop_action_text.set('手动控制已锁定；检查底盘控制板供电和串口连接。')
            else:
                self.stop_reason_text.set('手动模式：等待按键')
                self.stop_action_text.set('W/A/S/D 按住行驶，松开或按 R 停车。')
            return
        else:
            code = self.mission_data.get('stop_code', 'READY_NO_GOAL')
            # 预览完成但还没开始扫描时，不要把上次遗留的暂停状态显示成
            # 「人工暂停」：此时并没有行驶目标，只是等待点开始。
            if (self.coverage_data.get('phase') in ('PREPARED', 'IDLE') and
                    not self.mission_data.get('goal') and
                    code in ('USER_PAUSED', 'READY_NO_GOAL')):
                code = 'READY_NO_GOAL'
            recovery_code = self.recovery_data.get('code')
            if self.recovery_data.get('active'):
                self.stop_reason_text.set('停车原因：正在辅助定位')
                self.stop_action_text.set('小车仅在旋转空间安全时分段低速转动；按 R 可停止。')
                return
            if self.recovery_data.get('phase') == 'FAILED' and not self.amcl_ready():
                code = recovery_code
            actuator_reason = self.actuator_data.get('reason', '')
            if actuator_reason == 'STOP_PC_HEARTBEAT':
                code = 'NETWORK_LOST'
            elif self.odom_age is None or self.odom_age > 1.0:
                code = 'ODOMETRY_STALE'
            elif code not in ('USER_PAUSED', 'GOAL_REACHED') and \
                    self.auto_gate_reason == 'WAIT_MAP_LOCALISATION' and \
                    self.auto_map_state in ('AMCL_POSE_JUMP', 'AMCL_SCAN_MISMATCH'):
                message = ('检测到定位跳变' if self.auto_map_state == 'AMCL_POSE_JUMP'
                           else '实时雷达与地图不符')
                self.stop_reason_text.set('停车原因：' + message)
                self.stop_action_text.set(
                    '等待定位恢复后重规划。若一直未恢复，请退出自动模式，在地图上校准 AMCL。')
                return
            elif (not self.amcl_ready() and
                  not any(abs(float(v)) > .001 for v in self.auto_output) and
                  code not in (
                      'USER_PAUSED', 'GOAL_REACHED', 'LOCALIZATION_RECOVERY_FAILED',
                      'LOCALIZATION_ROTATION_UNSAFE')):
                # 只有"真的没在动"才报定位未就绪。车正在低速行进时 AMCL 本来
                # 就会边跑边修正（门控已改成不停车），此时再显示"停车原因：
                # 定位未就绪"会让用户以为车停下来校准了。
                code = 'LOCALIZATION_UNCERTAIN'
            elif code == 'MOVING':
                if any(abs(float(v)) > .001 for v in self.auto_output):
                    self.stop_reason_text.set('自动行驶中')
                    self.stop_action_text.set('当前路线正在执行；按 R 或“暂停”立即停车。')
                    return
                if self.auto_gate_reason == 'BRAKE_CHICKEN_VISION':
                    code = 'CHICKEN_DETECTED'
                elif self.auto_gate_reason == 'WAIT_CHICKEN_CAMERA':
                    code = 'CHICKEN_CAMERA_STALE'
                elif self.auto_gate_reason == 'WAIT_CHICKEN_CLEAR':
                    code = 'CHICKEN_CLEARING'
                elif self.auto_gate_reason == 'BRAKE_MAP_OBSTACLE':
                    # 地图里车头 5cm 内有障碍（旧家具/定位偏差）。
                    code = 'MAP_OBSTACLE'
                elif self.auto_gate_reason.startswith('BRAKE'):
                    self.stop_reason_text.set('停车原因：安全门控制动')
                    self.stop_action_text.set('等待板端确认障碍状态或清障。')
                    return
                elif not self.auto_gate_ready:
                    code = 'SENSOR_STALE'
                else:
                    self.stop_reason_text.set('自动导航已授权，当前速度为零')
                    self.stop_action_text.set('可能正在规划或等待路径更新；查看路线状态。')
                    return
        if code == 'ROUTE_OBSTACLE_WAIT':
            if not self.mission_data.get('route_obstacle_present', True):
                self.stop_reason_text.set('停车原因：正在确认清障')
                self.stop_action_text.set('确认连续无遮挡后，继续当前路线。')
                return
            if self.nav_data.get('checking_clearance'):
                self.stop_reason_text.set('停车原因：正在复核原障碍位置')
                self.stop_action_text.set('等待新雷达回波确认通行，确认后继续当前段。')
                return
            gap = (self.nav_data.get('front_gap')
                   if self.nav_data.get('phase') == 'OBSTACLE_WAIT' and
                   self.nav_data.get('obstacle_present', True) else None)
            if isinstance(gap, (int, float)):
                self.stop_reason_text.set(
                    '停车原因：路线障碍等待中 · 前方 %.0f cm' % (gap * 100))
            else:
                self.stop_reason_text.set('停车原因：路线障碍等待中')
            action = '等待清障，确认通行后继续当前段。'
            if self.mission_data.get('detour_pending'):
                remaining = self.nav_data.get('countdown')
                action = ('持续挡路，约 %.0f 秒后从当前车位重新规划。' % remaining
                          if isinstance(remaining, (int, float)) and remaining > 0
                          else '正在尝试从当前车位绕行。')
            elif self.mission_data.get('detour_unavailable'):
                action = '未找到安全绕行路线，保留当前段，等待清障。'
            self.stop_action_text.set(action)
            return
        if code == 'CHICKEN_DETECTED':
            remaining = self.nav_data.get('countdown')
            if self.nav_data.get('detour_unavailable'):
                action = '暂时无法安全绕行，保留当前扫描段。'
            elif isinstance(remaining, (int, float)) and remaining > 0:
                action = '持续挡路约 %.1f 秒后尝试绕行。' % remaining
            elif self.nav_data.get('detour_pending'):
                action = '正在检查绕行路线和车后空间。'
            else:
                action = '保留当前目标，等待相机确认可以通行。'
            self.stop_reason_text.set('停车原因：发现小鸡，停车等待')
            self.stop_action_text.set(action)
            return
        if code == 'CHICKEN_REAR_BLOCKED':
            self.stop_reason_text.set('停车原因：车后空间尚未确认安全')
            self.stop_action_text.set('保持停车，保留当前扫描段。')
            return
        if code == 'LIDAR_BACKING_OFF':
            self.stop_reason_text.set('避障状态：雷达检测到临时障碍，正在后退')
            self.stop_action_text.set('短距离后退后，从当前车位重新规划绕行。')
            return
        if code == 'CHICKEN_BACKING_OFF':
            self.stop_reason_text.set('避障状态：低速后退')
            self.stop_action_text.set('相机确认无遮挡后规划绕行，接回当前扫描段。')
            return
# 把推断出的 code 翻译成 (标题, 建议)；定位恢复失败时补充具体的 recovery detail。
        title, action = STOP_LABELS.get(code, (code, '保持停车并检查状态。'))
        if code in ('LOCALIZATION_RECOVERY_FAILED',
                    'LOCALIZATION_ROTATION_UNSAFE', 'SENSOR_STALE') and \
                self.recovery_data.get('phase') == 'FAILED':
            detail = self.recovery_data.get('detail', '')
            action = RECOVERY_DETAILS.get(detail, detail or action)
        self.stop_reason_text.set('停车原因：' + title)
        self.stop_action_text.set(action)

# 搭建完整界面（长页面，可滚动）。从上到下依次是：
# 标题栏+连接控制、状态条、Wi-Fi、雷达/实时地图、建图、键盘遥控+滑块、
# 三个状态卡片、路径预览、停车原因、点到点导航按钮、定位恢复、摄像头、页脚。
    def build_ui_long(self):
        theme = ttk.Style(self.root)
        theme.theme_use('clam')
        theme.configure('TCombobox', padding=6, fieldbackground=PANEL_DARK,
                        background=SECONDARY, foreground=TEXT, arrowcolor=TEXT,
                        bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER)
        theme.map('TCombobox', fieldbackground=[('readonly', PANEL_DARK)],
                  foreground=[('readonly', TEXT)],
                  selectbackground=[('readonly', PANEL_DARK)],
                  selectforeground=[('readonly', TEXT)])
# 整页内容放在同一个滚动画布中；滚轮可用，但不显示滚动条。
        viewport = tk.Frame(self.root, bg=BACKGROUND)
        viewport.pack(fill='both', expand=True, padx=20)
        self.scroll_canvas = tk.Canvas(viewport, bg=BACKGROUND, highlightthickness=0)
        self.scroll_canvas.pack(fill='both', expand=True)
        body = tk.Frame(self.scroll_canvas, bg=BACKGROUND)
        window_id = self.scroll_canvas.create_window((0, 0), window=body, anchor='nw')
        body.bind('<Configure>', lambda _e: self.scroll_canvas.configure(
            scrollregion=self.scroll_canvas.bbox('all')))
        self.scroll_canvas.bind('<Configure>', lambda e: self.scroll_canvas.itemconfigure(
            window_id, width=e.width))
        self.root.bind_all('<MouseWheel>', lambda e: self.scroll_canvas.yview_scroll(
            int(-e.delta/120), 'units'), add='+')
        if self.local:
            self.root.bind_all('<Button-4>', lambda _e: self.scroll_canvas.yview_scroll(
                -3, 'units'), add='+')
            self.root.bind_all('<Button-5>', lambda _e: self.scroll_canvas.yview_scroll(
                3, 'units'), add='+')
        body.grid_columnconfigure(0, weight=1)
        body.grid_columnconfigure(1, weight=1)
        top = tk.Frame(body, bg=BACKGROUND)
        top.grid(row=0, column=0, columnspan=2, sticky='ew')

        header = tk.Frame(top, bg=BACKGROUND, padx=4, pady=15)
        header.pack(fill='x')
        brand = tk.Frame(header, bg=BACKGROUND)
        brand.pack(side='left')
        self.label(brand, '夏树科技  /  TARKBOT', 9, BLUE, True).pack(anchor='w')
        tk.Label(brand, text='全屋覆盖控制台', font=PAGE_FONT,
                 fg=TEXT, bg=BACKGROUND).pack(anchor='w', pady=(3, 0))
        controls = tk.Frame(header, bg=BACKGROUND)
        controls.pack(side='right')
        if not self.local:
            self.label(controls, '小车 IP', 10, MUTED).pack(side='left', padx=(0, 7))
        self.host_entry = tk.Entry(controls, textvariable=self.host, width=16,
                                   bg=PANEL_DARK, fg=TEXT, insertbackground=TEXT,
                                   relief='flat', font=(UI_FONT, 11),
                                   highlightthickness=1, highlightbackground=BORDER,
                                   highlightcolor=BORDER)
        if not self.local:
            self.host_entry.pack(side='left', ipady=9, padx=(0, 8))
        self.host_entry.bind('<Return>', self.finish_ip_edit)
        self.host_entry.bind('<Escape>', self.finish_ip_edit)
        self.host_entry.bind('<FocusIn>', lambda _e: self.keyboard_text.set(
            '正在编辑 IP；按 Enter 或 Esc 返回键盘遥控'))
        self.connect_button = self.ui_button(controls, '连接本机' if self.local else '连接小车', self.connect,
                                             role='primary')
        self.connect_button.pack(side='left', padx=(0, 7))
        self.ui_button(controls, '断开并停车', self.disconnect).pack(side='left')

# 顶部状态条：连接状态(红)、详细信息、运动状态(右)。
        status = self.card(top, padx=16, pady=10)
        status.pack(fill='x')
        self.status_label = self.label(status, '', 11, RED, True, textvariable=self.status_text)
        self.status_label.pack(side='left')
        self.status_text.trace_add('write', lambda *_: self.refresh_status_color())
        self.label(status, '', 10, MUTED, textvariable=self.detail_text).pack(side='left', padx=14)
        self.motion_label = self.label(status, '', 11, ACCENT, True,
                                       textvariable=self.motion_text)
        self.motion_label.pack(side='right')
        wifi = tk.Frame(top, bg=BACKGROUND, padx=4, pady=7)
        wifi.pack(fill='x')
        self.label(wifi, '', 10, MUTED, textvariable=self.wifi_text).pack(side='left')

# 左上：雷达俯视图画布 + 量程 +/- 按钮。
        radar_panel = self.card(body)
        radar_panel.grid(row=1, column=0, columnspan=2 if self.compact else 1,
                         sticky='nsew', padx=(0, 0 if self.compact else 6), pady=(8, 0))
        self.heading(radar_panel, '雷达俯视图').pack(anchor='w')
        self.radar = tk.Canvas(radar_panel, bg=PANEL_DARK, height=450,
                               highlightthickness=1, highlightbackground=BORDER)
        self.radar.pack(fill='both', expand=True, pady=(8, 5))
        self.radar.bind('<Configure>', lambda _e: self.draw_radar())
        radar_footer = tk.Frame(radar_panel, bg=PANEL)
        radar_footer.pack(fill='x')
        self.label(radar_footer, '', 9, MUTED, textvariable=self.scan_text).pack(side='left')
        self.ui_button(radar_footer, '−', lambda: self.zoom(1),
                       width=2, padx=5, pady=2).pack(side='right')
        self.zoom_label = self.label(radar_footer, '5 m', 9, MUTED)
        self.zoom_label.pack(side='right', padx=6)
        self.ui_button(radar_footer, '+', lambda: self.zoom(-1),
                       width=2, padx=5, pady=2).pack(side='right')

# 右上：实时建图画布（Hector 发布的 /map，1Hz）。
        live_panel = self.card(body)
        live_panel.grid(row=2 if self.compact else 1, column=0 if self.compact else 1,
                        columnspan=2 if self.compact else 1, sticky='nsew',
                        padx=(0 if self.compact else 6, 0), pady=(8, 0))
        self.heading(live_panel, '实时建图 · 灰色尚未扫描').pack(anchor='w')
        self.map_canvas = tk.Canvas(live_panel, bg=PANEL_DARK, height=450,
                                     highlightthickness=1, highlightbackground=BORDER)
        self.map_canvas.pack(fill='both', expand=True, pady=(8, 5))
        self.map_canvas.bind('<Configure>', lambda _e: self.draw_live_map())
        self.label(live_panel, '', 9, MUTED, textvariable=self.live_map_status).pack(anchor='w')

# 房间建图控制区：只保留 开始/保存/停止 三个按钮。
# 地图选择已挪到「全屋扫描」区，建图与扫描职责分开。
        map_panel = self.card(body)
        map_panel.grid(row=3 if self.compact else 2, column=0, columnspan=2,
                       sticky='ew', pady=(12, 0))
        map_controls = tk.Frame(map_panel, bg=PANEL)
        map_controls.pack(fill='x')
        self.heading(map_controls, '房间建图').pack(side='left', padx=(0, 16))
        self.map_buttons = {}
        for label, action in (('开始建图', 'map_start'), ('保存地图', 'map_save'),
                              ('停止建图', 'map_stop')):
            button = self.ui_button(map_controls, label,
                                    lambda a=action: self.map_action(a),
                                    role='primary' if action == 'map_save' else 'secondary',
                                    state='disabled')
            button.pack(side='left', padx=(0, 7))
            self.map_buttons[action] = button
        self.label(map_panel, '', 9, MUTED, textvariable=self.map_text,
                   wraplength=900, justify='left').pack(anchor='w', pady=(6, 0))

# 键盘遥控区：按键、停车操作和速度设置分行摆放，窄窗口也不会裁切。
        workspace = tk.Frame(body, bg=BACKGROUND)
        workspace.grid(row=4 if self.compact else 3, column=0, columnspan=2, sticky='ew')
        workspace.grid_columnconfigure(0, weight=1, uniform='workspace')
        workspace.grid_columnconfigure(1, weight=1, uniform='workspace')
        workspace.grid_rowconfigure(0, weight=1)
        controls_stack = tk.Frame(workspace, bg=BACKGROUND)
        controls_stack.grid(row=0, column=0, columnspan=2 if self.compact else 1,
                            sticky='nsew', padx=(0, 0 if self.compact else 6))
        key_panel = self.card(controls_stack, padx=20, pady=20)
        key_panel.pack(fill='x', pady=(12, 0))
        key_left = tk.Frame(key_panel, bg=PANEL)
        key_left.pack(fill='x')
        self.heading(key_left, '键盘遥控').pack(anchor='w')
        key_row = tk.Frame(key_left, bg=PANEL)
        key_row.pack(anchor='w', pady=(10, 0))
        for letter, meaning, key in (('W','前进','w'), ('A','左转','a'),
                                     ('S','后退','s'), ('D','右转','d')):
            button = self.make_key(key_row, letter, meaning, key)
            button.pack(side='left', padx=(0, 8))
        actions_row = tk.Frame(key_left, bg=PANEL)
        actions_row.pack(fill='x', pady=(10, 0))
        self.ui_button(actions_row, 'R 停车', self.emergency_stop, role='danger',
                       padx=18, pady=10).pack(side='left', padx=(0, 8))
        self.ui_button(actions_row, '激活键盘', self.activate_keyboard,
                       padx=18, pady=10).pack(side='left')
        self.label(key_left, '', 9, MUTED, textvariable=self.keyboard_text).pack(
            anchor='w', pady=(10, 0))
        settings = tk.Frame(key_panel, bg=PANEL)
        settings.pack(fill='x', pady=(18, 0))
        self.heading(settings, '速度设置').pack(anchor='w')
        sliders = tk.Frame(settings, bg=PANEL)
        sliders.pack(fill='x', pady=(8, 0))
        self.speed_scales = []
        for column, (title, variable, low, high, step) in enumerate((
            ('前进 m/s', self.linear_speed, .02, .10, .01),
            ('后退 m/s', self.reverse_speed, .02, .05, .01),
            ('转向 rad/s', self.turn_speed, .10, .50, .05))):
            sliders.grid_columnconfigure(column, weight=1, uniform='speed')
            group = tk.Frame(sliders, bg=PANEL)
            group.grid(row=0, column=column, sticky='ew',
                       padx=(0, 12) if column < 2 else (0, 0))
            info = tk.Frame(group, bg=PANEL)
            info.pack(fill='x')
            self.label(info, title, 9, MUTED).pack(side='left')
            value_label = self.label(info, '%.2f' % variable.get(), 9, TEXT, True)
            value_label.pack(side='right')
            def changed(value, display=value_label):
                display.configure(text='%.2f' % value)
                self.on_speed_changed(value)
            scale = SpeedSlider(group, variable, low, high, step, changed)
            scale.pack(fill='x', pady=(6, 0))
            self.speed_scales.append(scale)

# 三个状态卡片已移除（AMCL 定位 / A* 路径规划 / 全屋覆盖调度）。
# 相关信息现在直接显示在雷达、路径预览、停车原因和扫描进度区。
# 路径与覆盖预览画布：黄=A*路线，蓝=覆盖工作行，红=目标点。
        route_panel = self.card(workspace, padx=8, pady=10)
        route_panel.grid(row=1 if self.compact else 0, column=0 if self.compact else 1,
                         columnspan=2 if self.compact else 1, sticky='nsew',
                         padx=(0 if self.compact else 6, 0), pady=(12, 0))
        self.heading(route_panel, '路径与覆盖预览').pack(anchor='w')
        self.route_stage = tk.Frame(route_panel, bg=PANEL_DARK, height=560,
                                    highlightthickness=1, highlightbackground=BORDER)
        self.route_stage.pack(fill='both', expand=True, pady=(8, 5))
        self.route_canvas = tk.Canvas(self.route_stage, bg=PANEL_DARK,
                                      highlightthickness=0)
        self.route_canvas.pack(fill='both', expand=True)
        self.route_canvas.bind('<Configure>', lambda _e: self.draw_route_canvas())
        self.label(route_panel, '青色：进圈路线  蓝色：覆盖工作行  橙色：扫描路线  绿色：扫描终点  红色：目标点',
                   9, MUTED).pack(anchor='w')

# 安全状态与顶部信息同在页面中，滚动时一起移出视野。
        reason_panel = self.card(top, padx=16, pady=10)
        reason_panel.pack(fill='x', pady=(0, 8))
        self.heading(reason_panel, '安全状态', BLUE).pack(anchor='w')
        self.label(reason_panel, '', 11, TEXT, textvariable=self.stop_reason_text,
                   wraplength=1050, justify='left').pack(anchor='w', pady=(5, 0))
        self.label(reason_panel, '', 10, MUTED, textvariable=self.stop_action_text,
                   wraplength=1050, justify='left').pack(anchor='w', pady=(3, 0))

# 全屋扫描控制区：选择地图 -> 选起点 -> 启动 -> 校准 -> 准备 -> 开始 -> 暂停/继续 -> 回起点。
# 内部仍复用点到点的 mission->navigator 安全链，但界面只暴露全屋扫描入口。
        patrol_panel = self.card(controls_stack, padx=20, pady=20)
        patrol_panel.pack(fill='x', pady=(12, 0))
        self.heading(patrol_panel, '全屋扫描').pack(anchor='w')

        # 第一行：地图选择 + 打开地图选起点。建图区保存好的地图在这里选。
        scan_select = tk.Frame(patrol_panel, bg=PANEL)
        scan_select.pack(fill='x', pady=(14, 8))
        self.label(scan_select, '扫描地图', 10, MUTED).pack(side='left', padx=(0, 6))
        self.scan_map_picker = ttk.Combobox(scan_select, textvariable=self.map_choice,
                                            state='readonly', width=16,
                                            font=(UI_FONT, 10))
        self.scan_map_picker.pack(side='left', padx=(0, 12))
        self.view_map_button = self.ui_button(scan_select, '打开地图查看',
                                               self.request_view_map_for_scan)
        self.view_map_button.pack(side='left')
        self.label(patrol_panel, '', 10, TEXT, textvariable=self.start_point_text,
                   wraplength=650, justify='left').pack(anchor='w', pady=(8, 0))

        # 第二行：扫描流程按钮。
        scan_actions = tk.Frame(patrol_panel, bg=PANEL)
        scan_actions.pack(fill='x', pady=(14, 0))
        self.auto_buttons = {}
        # AMCL 常驻后台使用：预览时自动启动并锁定起点，界面不提供额外的定位按钮。
        main_buttons = (
            ('全屋扫描预览', 'preview'),
            ('全屋扫描开始', 'scan_start'),
            ('离线扫描', 'scan_offline'),
        )
        for title, action in main_buttons:
            button = self.ui_button(scan_actions, title,
                                    lambda a=action: self.auto_action(a),
                                    role='primary' if action == 'scan_start' else 'secondary',
                                    state='disabled',
                                    padx=18, pady=11)
            button.pack(side='left', fill='x', expand=True, padx=(0, 12))
            self.auto_buttons[action] = button
        # 辅助按钮单独一行，窄窗口下仍能完整显示。
        secondary_actions = tk.Frame(patrol_panel, bg=PANEL)
        secondary_actions.pack(fill='x', pady=(10, 0))
        for title, action in (('暂停', 'pause'), ('继续', 'scan_resume'),
                              ('回扫描起点', 'abort_home'), ('退出自动模式', 'stop')):
            button = self.ui_button(secondary_actions, title,
                                    lambda a=action: self.auto_action(a),
                                    role='primary' if action == 'scan_resume' else 'secondary',
                                    state='disabled', padx=14, pady=9)
            button.pack(side='left', fill='x', expand=True, padx=(0, 10))
            self.auto_buttons[action] = button
        self.label(patrol_panel, '', 10, MUTED, textvariable=self.auto_text,
                   wraplength=1100, justify='left').pack(anchor='w', pady=(16, 0))
        self.label(patrol_panel, '', 10, MUTED, textvariable=self.loc_text,
                   wraplength=1150, justify='left').pack(anchor='w', pady=(12, 0))
# 扫描进度与方向校准状态显示行。
        scan_status = tk.Frame(patrol_panel, bg=PANEL)
        scan_status.pack(fill='x', pady=(14, 0))
        self.coverage_text = tk.StringVar(value='全屋扫描：未开始')
        # 起点锁定状态：由 AMCL 位姿直接给出，不涉及任何手点/手动校准。
        self.yaw_status_text = tk.StringVar(value='扫描起点锁定：未开始')
        self.label(scan_status, '', 10, TEXT, textvariable=self.coverage_text,
                   wraplength=520).pack(side='left', padx=(0, 20))
        recovery_row = tk.Frame(patrol_panel, bg=PANEL)
        recovery_row.pack(fill='x', pady=(10, 0))
        self.checkpoint_text = tk.StringVar(value='')
        self.label(recovery_row, '', 10, MUTED, textvariable=self.checkpoint_text,
                   wraplength=520, justify='left').pack(anchor='w')
        self.checkpoint_button = self.ui_button(recovery_row, '核对上次扫描',
                                                self.checkpoint_action, state='disabled')
        self.checkpoint_button.pack(anchor='w', pady=(4, 0))

        camera_panel = self.card(controls_stack)
        camera_panel.pack(fill='both', expand=True, pady=(12, 0))
        camera_header = tk.Frame(camera_panel, bg=PANEL)
        camera_header.pack(fill='x')
        self.heading(camera_header, '摄像头').pack(side='left')
        self.camera_button = self.ui_button(camera_header, '启用相机',
                                             self.start_camera, state='disabled')
        self.camera_stop_button = self.ui_button(camera_header, '关闭相机',
                                                  self.stop_camera, state='disabled')
        self.camera_stop_button.pack(side='right')
        self.camera_button.pack(side='right', padx=(0, 8))
        self.camera_view = tk.Canvas(camera_panel, width=1, height=235, bg=PANEL_DARK,
                                     highlightthickness=1, highlightbackground=BORDER)
        self.camera_picture = self.camera_view.create_image(0, 0)
        self.camera_placeholder = self.camera_view.create_text(
            0, 0, text='连接小车后点击“启用相机”', fill=MUTED, font=(UI_FONT, 12))
        self.camera_view.bind('<Configure>', lambda _e: self.draw_camera_view())
        self.camera_view.pack(fill='both', expand=True, pady=(8, 5))
        self.label(camera_panel, '', 9, MUTED,
                   textvariable=self.camera_text).pack(anchor='w')

# 页脚安全提示。
        footer = tk.Frame(self.root, bg=BACKGROUND, padx=20, pady=6)
        footer.pack(fill='x')
        self.label(footer, '在线遥控断线或松开按键即停车。离线扫描由小车执行，重连后可暂停。',
                   9, MUTED).pack(anchor='w')
        self.draw_view()

# 在 IP 输入框按 Enter/Esc 时：把焦点还给遥控区并返回 'break' 阻止事件继续传播。
    def finish_ip_edit(self, _event=None):
        self.activate_keyboard()
        return 'break'

# 激活键盘遥控：把焦点设回主窗口，更新提示文字。
    def activate_keyboard(self):
        self.root.focus_set()
        self.keyboard_text.set('键盘遥控已激活：按住 W/A/S/D，按 R 停车')

# 鼠标点到地址栏以外的地方时，若焦点仍在地址栏，就还给主窗口，
# 这样用户从“改地址”切回“开遥控”不需要额外操作。
    def on_pointer_release_focus(self, event):
        if getattr(self, 'host_entry', None) is None:
            return
        if event.widget is self.host_entry:
            return
        if self.root.focus_get() == self.host_entry:
            self.root.focus_set()

# 在 Windows 上用 ctypes 调用 imm32，禁用本窗口输入法，
# 防止中文输入法拦截/吞掉 W/A/S/D 按键；非 Windows 平台直接返回。
    def disable_control_ime(self):
        """Keep the Windows Chinese IME from consuming movement keys."""
        if sys.platform != 'win32':
            return
        from ctypes import wintypes
        try:
            imm = ctypes.windll.imm32
            imm.ImmAssociateContextEx.argtypes = (
                wintypes.HWND, wintypes.HANDLE, wintypes.DWORD)
            imm.ImmAssociateContextEx.restype = wintypes.BOOL
            imm.ImmAssociateContextEx(self.root.winfo_id(), None, 0x0001)
            imm.ImmAssociateContext.argtypes = (wintypes.HWND, wintypes.HANDLE)
            imm.ImmAssociateContext.restype = wintypes.HANDLE
            imm.ImmAssociateContext(self.root.winfo_id(), None)
        except (AttributeError, OSError):
            pass

# 生成一个方向按钮：绑定按下/释放/鼠标移出三个事件，移出也当松手。
    def make_key(self, parent, letter, meaning, key):
        button = HoverButton(parent, hover_bg=SKY_300, role_bg=SECONDARY,
                             text=letter + '\n' + meaning, command=None,
                             bg=SECONDARY, fg=SKY_900,
                             activeforeground=SKY_900,
                             cursor='hand2',
                             font=BUTTON_FONT,
                             padx=13, pady=7)
        button.bind('<ButtonPress-1>', lambda _event: self.mouse_press(key))
        button.bind('<ButtonRelease-1>', lambda _event: self.mouse_release())
        button.bind('<Leave>', lambda _event: self.mouse_release(), add='+')
        return button

# 雷达量程缩放：限制在 2~8 米，更新标签并重绘。
    def zoom(self, direction):
        self.range_m = max(2.0, min(8.0, self.range_m + direction))
        self.zoom_label.configure(text='%d m' % self.range_m)
        self.draw_radar()

# 切换左栏视图模式（radar/map）。
    def set_view(self, mode):
        self.view_mode = mode
        self.live_map_status.set(self.live_map_text)
        self.draw_view()

# 重绘三个画布：雷达、实时地图、路径预览。
    def draw_view(self):
        self.draw_radar()
        self.draw_live_map()
        self.draw_route_canvas()

# 绘制实时建图画面：把灰度图按画布缩放后显示，
# 若收到 live_robot 则在图上画蓝色小车圆点+朝向箭头，并覆盖颜色图例。
    def draw_live_map(self):
        canvas = self.map_canvas
        canvas.delete('all')
        width = max(canvas.winfo_width(), 300)
        height = max(canvas.winfo_height(), 300)
        if self.live_map is None:
            canvas.create_text(width/2, height/2,
                text='等待建图数据\n灰色：未扫描  白色：空地  黑色：障碍',
                fill=MUTED, font=(UI_FONT, 13), justify='center')
            return
        source = self.live_map
        scale = min((width-24)/float(source.width), (height-24)/float(source.height))
        shown_width = max(1, int(source.width*scale))
        shown_height = max(1, int(source.height*scale))
        shown = source.resize((shown_width, shown_height), RESAMPLING.NEAREST)
        self.live_map_photo = ImageTk.PhotoImage(shown)
        x0 = (width-shown_width)/2.0
        y0 = (height-shown_height)/2.0
        canvas.create_image(x0, y0, image=self.live_map_photo, anchor='nw')
        if self.live_robot:
            rx, ry, yaw = self.live_robot
            x = x0 + rx*scale
            y = y0 + ry*scale
            if x0 <= x <= x0+shown_width and y0 <= y <= y0+shown_height:
                canvas.create_oval(x-7, y-7, x+7, y+7,
                                   fill=MAP_BLUE, outline='white', width=2)
                canvas.create_line(x, y, x+18*math.cos(yaw),
                                   y-18*math.sin(yaw),
                                   fill=MAP_BLUE, width=3, arrow='last')
        canvas.create_rectangle(5, 5, min(width-5, 610), 34,
                                fill=PANEL_DARK, outline='')
        canvas.create_text(12, 10, anchor='nw', fill=TEXT,
            text='灰色 未扫描    白色 已知空地    黑色 障碍    蓝色 小车',
            font=(UI_FONT, 10))

# 绘制雷达俯视图：画距离同心圆与十字轴，把每个雷达点映射到画布，
# 中央蓝色三角代表小车。x = cx - left*scale, y = cy - forward*scale（左为负x）。
    def draw_radar(self):
        canvas = self.radar
        canvas.delete('all')
        width = max(canvas.winfo_width(), 300)
        height = max(canvas.winfo_height(), 300)
        cx, cy = width / 2.0, height / 2.0
        radius = min(width, height) * 0.46
        scale = radius / self.range_m
        for meters in range(1, int(self.range_m) + 1):
            r = meters * scale
            canvas.create_oval(cx-r, cy-r, cx+r, cy+r, outline=SKY_200)
            canvas.create_text(cx+5, cy-r-5, text='%d m' % meters,
                               fill=SKY_600, anchor='sw', font=(UI_FONT, 9))
        canvas.create_line(cx, cy-radius, cx, cy+radius, fill=SKY_200)
        canvas.create_line(cx-radius, cy, cx+radius, cy, fill=SKY_200)
        for forward, left in self.points:
            x = cx - left * scale
            y = cy - forward * scale
            if 0 <= x < width and 0 <= y < height:
                canvas.create_oval(x-2, y-2, x+2, y+2,
                                   fill=ACCENT, outline='')
        canvas.create_polygon(cx, cy-15, cx-11, cy+12, cx+11, cy+12,
                              fill=MAP_BLUE, outline=SKY_50)

# 地图坐标 -> 画布像素坐标的辅助函数：
# 用 meta 里的 origin/resolution/裁切偏移/stride/旋转角，做旋转+缩放+Y轴翻转。
# 供路径、工作行、目标点、AMCL 车位叠加到地图上时定位。
    def map_pixel(self, point):
        meta = self.route_meta if self.route_map is not None else self.map_meta
        if not meta:
            return None
        origin_x, origin_y, resolution, x0, y1, stride = meta[:6]
        if resolution <= 0 or stride <= 0:
            return None
        dx, dy = point[0]-origin_x, point[1]-origin_y
        yaw = meta[6] if len(meta) > 6 else 0.0
        gx = (math.cos(yaw)*dx+math.sin(yaw)*dy)/resolution
        gy = (-math.sin(yaw)*dx+math.cos(yaw)*dy)/resolution
        return (gx-x0)/stride, (y1-1-gy)/stride

# 绘制「路径与覆盖预览」画布：底图(静态地图优先，否则实时地图)，
# 叠加蓝色覆盖工作行、黄色 A* 路线、红色目标点、AMCL 当前车位(蓝可信/红不可靠)。
    def draw_route_canvas(self):
        canvas = self.route_canvas
        canvas.delete('all')
        width = max(canvas.winfo_width(), 1)
        height = max(canvas.winfo_height(), 1)
        source = self.route_map if self.route_map is not None else self.live_map
        if source is None:
            canvas.create_text(width/2, height/2, text='等待地图与巡航路线',
                               fill=MUTED, font=(UI_FONT, 13))
            return
        scale_x = width / float(source.width)
        scale_y = height / float(source.height)
        self.route_map_photo = ImageTk.PhotoImage(source.resize(
            (width, height), RESAMPLING.NEAREST))
        canvas.create_image(0, 0, image=self.route_map_photo, anchor='nw')
        def screen(point):
            pixel = self.map_pixel(point)
            return (pixel[0]*scale_x, pixel[1]*scale_y) if pixel else None
        boundary = [screen(p) for p in self.scan_polygon] if self.route_map is not None else []
        if len(boundary) >= 3 and all(boundary):
            canvas.create_line(*[value for point in boundary for value in point],
                               *boundary[0], fill='#ff6262', width=2)
        for a, b in self.lane_segments:
            pa, pb = screen(a), screen(b)
            if pa and pb:
                canvas.create_line(*pa, *pb, fill=MAP_BLUE, width=2)
        entry_route = [screen(p) for p in self.coverage_entry_path]
        entry_route = [p for p in entry_route if p]
        if len(entry_route) > 1:
            canvas.create_line(*[v for p in entry_route for v in p],
                               fill='#46d4ef', width=3)
        # 橙色为圈内蛇形路线；回进圈点另画实际 A* 路径。
        scan_route = (self.coverage_route[:-1] if self.coverage_return_path
                      else self.coverage_route)
        cov_route = [screen(p) for p in scan_route]
        cov_route = [p for p in cov_route if p]
        if len(cov_route) > 1:
            coords = [number for point in cov_route for number in point]
            canvas.create_line(*coords, fill='#ff9d3d', width=2, dash=(4, 2))
        return_route = [screen(p) for p in self.coverage_return_path]
        return_route = [p for p in return_route if p]
        if len(return_route) > 1:
            canvas.create_line(*[v for p in return_route for v in p],
                               fill='#3ddc84', width=2, dash=(5, 3))
        route = [screen(p) for p in self.route_points]
        route = [p for p in route if p]
        if len(route) > 1:
            coords = [number for point in route for number in point]
            canvas.create_line(*coords, fill='#f5c957', width=3)
        for obstacle in self.route_obstacle_points:
            marker = screen(obstacle)
            if marker:
                x, y = marker
                canvas.create_oval(x-5, y-5, x+5, y+5,
                                   fill=RED, outline='#ffffff')
        if self.route_target:
            target = screen(self.route_target)
            if target:
                x, y = target
                canvas.create_oval(x-7, y-7, x+7, y+7, fill=RED, outline=TEXT)
        if self.coverage_entry_point and not self.coverage_home_point:
            marker = screen(self.coverage_entry_point)
            if marker:
                x, y = marker
                canvas.create_oval(x-7, y-7, x+7, y+7,
                                   fill='#46d4ef', outline='#ffffff')
                canvas.create_text(x, y-14, text='计划进圈点', fill='#46d4ef')
        # 进圈后才显示绿色终点，避免 AMCL 调整时提前锁终点。
        if self.coverage_home_point:
            # 路线存在时以路线最后一格为准（它就是最后一段目标，必然等于
            # 闭环 home）；这样即使 home 被晚到的消息改动，标记也不会跑出路线。
            closed_end = (self.coverage_route[-1] if self.coverage_route
                          else self.coverage_home_point)
            home = screen(closed_end)
            if home:
                x, y = home
                canvas.create_oval(x-9, y-9, x+9, y+9,
                                   fill='#3ddc84', outline='#ffffff', width=2)
                canvas.create_text(x, y-15,
                                   text='终点（进圈点）' if self.coverage_entry_path
                                        else '起/终点', fill='#3ddc84',
                                   font=(UI_FONT, 9, 'bold'))
        pose = self.route_display_pose()
        if pose is not None:
            robot = screen(pose[:2])
            if robot:
                x, y = robot
                heading = pose[2]-(self.route_meta[6]
                    if self.route_meta and len(self.route_meta)>6 else 0.0)
                stale = self.displayed_pose_is_stale()
                color = AMBER if stale else MAP_BLUE if self.amcl_ready() else RED
                canvas.create_oval(x-8, y-8, x+8, y+8, fill='' if stale else color,
                                   outline=color if stale else TEXT, width=2)
                canvas.create_line(x, y, x+25*math.cos(heading),
                                   y-25*math.sin(heading), fill=color,
                                   width=3, arrow='last')
                if stale:
                    canvas.create_text(x, y+14, text='上次确认车位',
                                       fill=color, anchor='n')
        if self.live_robot and self.route_map is None:
            x, y, _ = self.live_robot
            x, y = x*scale_x, y*scale_y
            canvas.create_oval(x-6, y-6, x+6, y+6,
                               fill=MAP_BLUE, outline=TEXT)

# 点「连接小车」：先取消待重连任务，校验 IP 格式与私钥文件是否存在，
# 递增 generation，开启后台线程 probe_hosts 去探测候选地址。
# 两块板子分别使用自己的 SSH 密钥和用户。
    def connect(self):
        self.cancel_reconnect()
        if self.process is not None or self.connecting:
            return
        # 点「连接」说明地址已经输完：把焦点还给遥控区。
        # 否则焦点一直留在地址栏，后面按 W/A/S/D 会被输进地址，
        # 实测会变成 '203.0.113.43ssssssssdawawdawaw'，连接直接失败。
        if self.root.focus_get() == self.host_entry:
            self.root.focus_set()
        if self.local:
            self.generation += 1
            self.connect_button.configure(state='disabled')
            script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'start_bridge.sh')
            self.open_transport(['/bin/bash', script], self.generation)
            return
        host = self.host.get().strip()
        if not host or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-' for ch in host):
            messagebox.showerror('地址无效', '请输入小车的 IP 地址或主机名。')
            return
        key = os.path.join(os.environ.get('USERPROFILE', ''), '.ssh',
                           ROBOT_SSH_KEY)
        if not os.path.isfile(key):
            messagebox.showerror('缺少 SSH 公钥', '找不到登录密钥：\n' + key)
            return
        self.generation += 1
        generation = self.generation
        self.connecting = True
        self.connect_button.configure(state='disabled')
        self.status_text.set('查找小车…')
        self.detail_text.set('正在尝试已确认的小车地址')
        threading.Thread(target=self.probe_hosts, args=(host, key, generation),
                         daemon=True).start()

# 后台线程：对每个候选地址跑一次 ssh 'true' 探测；
# 用 -b 绑定本地网卡源地址；第一个成功(returncode==0)的即发 probe_ok 事件。
# 全部失败发 probe_failed。
    def probe_hosts(self, host, key, generation):
        flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        source_address = local_wifi_address()
        base = ['ssh', '-4', '-T', '-i', key, '-o', 'BatchMode=yes',
                '-o', 'ConnectTimeout=4', '-o', 'ConnectionAttempts=1',
                '-o', 'StrictHostKeyChecking=yes']
        if source_address:
            base[1:1] = ['-b', source_address]
        auto_find = (host in KNOWN_HOSTS or not host
                     or host == self.last_discovered_host)
        candidates = connection_candidates(host, self.last_discovered_host)
        # 三张 Wi-Fi 之间是互通的，所以不按“只探本网段”过滤；
        # 先并排 ping 一次（mDNS 名字 ping 不了，跳过），把通的地址排前面。
        testable = [c for c in candidates if not c.endswith('.local')]
        if len(testable) > 1:
            with ThreadPoolExecutor(max_workers=len(testable)) as pool:
                alive = list(pool.map(
                    lambda address: ping_address(address, source=source_address),
                    testable))
            reachable = [c for c, ok in zip(testable, alive) if ok]
            self.connection_logger.info(
                'Ping %s', ', '.join('%s=%s' % (c, ok)
                                     for c, ok in zip(testable, alive)))
            summary = '  '.join('%s %s' % (c, '通' if ok else '不通')
                                for c, ok in zip(testable, alive))
            self.queue_event(generation, {'type': 'probe_ping',
                                          'message': summary})
            if reachable:
                candidates = reachable + [c for c in candidates
                                          if c not in reachable]
        def attempt(candidate, alias=None):
            options = base[:]
            if alias:
                options += ['-o', 'HostKeyAlias=' + alias]
            try:
                result = subprocess.run(options + [ROBOT_USER + '@' + candidate, 'true'],
                                        stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL,
                                        timeout=7, creationflags=flags)
            except (OSError, subprocess.TimeoutExpired):
                return False
            return result.returncode == 0
        for candidate in candidates:
            # 手填的新 IP 与自动发现的新 IP 一样，按已保存的小车主机密钥
            # 校验身份；仍保持 StrictHostKeyChecking=yes，避免连错设备。
            # 上午版本就是这样做的：除 tarkbot.local 外都用同一份主机密钥，
            # 小车换网段后不需要重新接受指纹。
            alias = (None if not ORIN_PROFILE and candidate == ROBOT_HOST_NAME
                     else ROBOT_HOST_KEY_ALIAS)
            self.queue_event(generation, {'type': 'probe_checking',
                                          'host': candidate})
            if attempt(candidate, alias):
                self.queue_event(generation, {'type': 'probe_ok',
                                              'host': candidate, 'key': key,
                                              'host_key_alias': alias,
                                              'source_address': source_address})
                return
        if auto_find:
            self.queue_event(generation, {'type': 'probe_scanning'})
            for candidate in wifi_ssh_candidates():
                if candidate in candidates:
                    continue
                if attempt(candidate, ROBOT_HOST_KEY_ALIAS):
                    self.queue_event(generation, {'type': 'probe_ok',
                                                  'host': candidate, 'key': key,
                                                  'host_key_alias': ROBOT_HOST_KEY_ALIAS,
                                                  'source_address': source_address})
                    return
        self.queue_event(generation, {'type': 'probe_failed'})

# 探测全部失败：恢复按钮、清空传感器视图、安排退避重连。
    def probe_failed(self, generation):
        if generation != self.generation:
            return
        self.connecting = False
        self.connection_logger.info('SSH probe failed; candidates=%s',
                                    connection_candidates(
                                        self.host.get().strip(),
                                        self.last_discovered_host))
        self.connect_button.configure(state='normal')
        self.status_text.set('连接不稳定')
        self.detail_text.set('小车暂时无响应；可能是 Wi-Fi 信号弱，控制台将自动重试')
        self.clear_sensor_view()
        self.schedule_reconnect()

# 探测成功后真正建立 SSH 桥接：
# 启动 ssh ... 'bash start_bridge.sh'，拿到 stdin/stdout/stderr 管道；
# 起两个守护线程分别读 stdout(协议消息)与 stderr(告警)，再发 map_list 请求。
# ServerAliveInterval=3 / CountMax=5 用于约 15 秒内发现断线。
    def open_bridge(self, host, key, generation, host_key_alias=None, source_address=None):
        if generation != self.generation:
            return
        self.host.set(host)
        self.host_key_alias = host_key_alias
        if host not in KNOWN_HOSTS:
            self.last_discovered_host = host
        self.connection_logger.info('SSH bridge opening; host=%s', host)
        command = ['ssh', '-4', '-T', '-i', key, '-o', 'BatchMode=yes',
                   '-o', 'ConnectTimeout=20', '-o', 'ServerAliveInterval=3',
                   '-o', 'ServerAliveCountMax=5', ROBOT_USER + '@' + host,
                   'bash /home/' + ROBOT_USER + '/car_dashboard/start_bridge.sh']
        if ORIN_PROFILE:
            command[1:1] = ['-o', 'StrictHostKeyChecking=yes']
        if host_key_alias:
            command[1:1] = ['-o', 'HostKeyAlias=' + host_key_alias]
        if source_address:
            command[1:1] = ['-b', source_address]
        self.open_transport(command, generation)

    def open_transport(self, command, generation):
        self.control_busy = False
        try:
            flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
            self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            universal_newlines=True, encoding='utf-8',
                                            errors='replace', bufsize=1,
                                            creationflags=flags)
        except OSError as exc:
            self.connecting = False
            messagebox.showerror('连接失败', str(exc))
            self.connect_button.configure(state='normal')
            self.status_text.set('连接失败')
            self.schedule_reconnect()
            return
        self.connecting = False
        self.ssh_output = SSHOutput(self.process, label='本机控制通道' if self.local else 'SSH')
        threading.Thread(target=self.read_stream,
                         args=(self.process.stdout, generation, False, self.ssh_output),
                         daemon=True).start()
        threading.Thread(target=self.read_stream,
                         args=(self.process.stderr, generation, True),
                         daemon=True).start()
        self.last_hello_at = None
        self.last_connection_error = ''
        self.status_text.set('连接中…')
        self.detail_text.set('正在启动 ROS、底盘和雷达；相机暂缓启用')

# SSH 输出读取线程：stdout 只认 'CARAPP ' 前缀的 JSON 行，解析后放入 inbox；
# stderr 每行作为 warning 上报；stdout 结束(EOF)时发 'closed' 事件。
    def read_stream(self, stream, generation, is_error, output=None):
        for line in stream:
            line = line.strip()
            if is_error:
                if line:
                    self.queue_event(generation, {'type': 'warning',
                                                  'message': line[:220]})
                continue
            if not line.startswith('CARAPP '):
                continue
            try:
                event = json.loads(line[7:])
                if output is not None:
                    output.received()
                self.queue_event(generation, event)
            except (ValueError, TypeError):
                continue
        if not is_error:
            self.queue_event(generation, {'type': 'closed'})

# 把事件放入有界 inbox；若队列满，丢弃最旧一条再放新的，保证不会无限积压。
    def queue_event(self, generation, event):
        try:
            self.inbox.put_nowait((generation, event))
        except queue.Full:
            try:
                self.inbox.get_nowait()
                self.inbox.put_nowait((generation, event))
            except queue.Empty:
                pass

# 主线程消息泵：每轮最多处理 30 条事件（防止卡界面），
# 丢弃 generation 不匹配的旧消息，然后按 event['type'] 分派到各处理分支。
    def pump(self):
        for _ in range(30):
            try:
                generation, event = self.inbox.get_nowait()
            except queue.Empty:
                break
            if generation != self.generation:
                continue
            kind = event.get('type')
# 分支 probe_ok：探测成功，用成功的地址打开 SSH 桥接。
            if kind == 'probe_ok':
                self.open_bridge(event['host'], event['key'], generation,
                                 event.get('host_key_alias'), event.get('source_address'))
            elif kind == 'probe_scanning':
                self.detail_text.set('正在当前 Wi-Fi 中按小车 SSH 身份查找新 IP…')
            elif kind == 'probe_ping':
                self.detail_text.set('地址探测：' + event.get('message', ''))
            elif kind == 'probe_checking':
                self.detail_text.set('正在检查 ' + str(event.get('host', '')))
# 分支 probe_failed：探测失败处理。
            elif kind == 'probe_failed':
                self.probe_failed(generation)
# 分支 hello：桥接就绪，标记已连接、同步 auto_mode、重置重连间隔、请求地图列表。
            elif kind == 'hello':
                self.connected = True
                self.auto_mode = bool(event.get('auto_mode'))
                self.auto_busy = False
                self.last_hello_at = time.monotonic()
                self.connection_logger.info('ROS bridge connected')
                self.reconnect_delay_ms = 5000
                self.status_text.set('本机已连接' if self.local else
                                     '已连接（上一轮导航进程已重置）' if
                                     event.get('stale_cleaned') else '已连接')
                if event.get('offline_owned'):
                    self.scan_reconnect_pending = False
                    self.auto_text.set('已连回离线扫描，可在此暂停或退出')
                elif self.scan_reconnect_pending:
                    self.auto_text.set('已重新连接，正在读取上次扫描进度…')
                if self.map_text.get() == '地图：连接已断开':
                    self.map_text.set('地图：已重新连接，可开始建图或查看地图')
                self.update_map_buttons()
                self.refresh_stop_reason()
                self.send_messages([{'type': 'map_list'}])
# 分支 map_list：更新地图下拉框；过滤掉非法文件名，默认选中最后一个(最新)。
            elif kind == 'map_list':
                names = [name for name in event.get('names', [])
                         if isinstance(name, str) and
                         all(ch.isalnum() or ch in '_-' for ch in name)]
                self.scan_map_picker.configure(values=names)
                # 首次连接优先选最近的正式房间图；自动备份留在列表中供恢复。
                if names and self.map_choice.get() not in names:
                    rooms = [n for n in names if n.startswith('room_') and
                             not n.startswith('room_autosave_')]
                    self.map_choice.set(rooms[-1] if rooms else names[-1])
                if names:
                    self.map_text.set('地图：可查看 %s%s' %
                        (', '.join(names[:3]), ' 等' if len(names)>3 else ''))
            elif kind == 'scan_checkpoint':
                self.show_scan_checkpoint(event.get('data'), event.get('error'))
# 分支 plan_preview：A* 预览结果。只接受当前选中地图的结果（name 匹配）；
# 更新路线画布；若有 pending_navigation 且 request_id 匹配，
# 说明「从当前车位核对路线」成功，此时才真正提交 goal/resume 目标。
            elif kind == 'plan_preview':
                if not self.saved_map_info or event.get('name') != self.saved_map_info['name']:
                    continue
                self.saved_plan_path = event.get('points', [])
                self.route_points = self.saved_plan_path
                message = event.get('message', '无结果')
                self.route_text.set('静态 A* 预览：%s · %d 个路径点' %
                                    (message, len(self.saved_plan_path)))
                if self.map_window is not None and self.map_window.winfo_exists():
                    self.plan_preview_text.set('规划结果：%s；%d 个路径点，仅供预览' %
                                               (message, len(self.saved_plan_path)))
                self.draw_route_canvas()
                self.draw_saved_map()
# 处理待提交的导航任务：核对路线通过后，按 new/continue 发 point_goal/point_resume。
                pending = self.pending_navigation
                if pending and event.get('request_id') == pending['request_id']:
                    self.pending_navigation = None
                    self.auto_busy = False
                    if self.saved_plan_path and self.amcl_ready() and self.auto_gate_ready:
                        if pending['kind'] == 'continue':
                            payload = {'type': 'point_resume'}
                        else:
                            payload = {'type': 'point_goal',
                                       'x': pending['goal'][0], 'y': pending['goal'][1]}
                        if self.send_messages([payload]):
                            self.auto_text.set('已从 AMCL 当前车位规划，目标已提交')
                        else:
                            self.auto_text.set('连接中断，未提交目标')
                    else:
                        self.auto_text.set('当前位置无法规划安全路线，或定位/传感器未就绪')
                self.update_auto_buttons()
# 分支 localisation：板端用激光-地图一致性校验 AMCL 位姿的结果。
# 只有 VERIFIED 才算"定位可信"；CHECKING/REJECTED/FAILED 都不许锁起点和起步。
            elif kind == 'localisation':
                state = event.get('state')
                self.localisation_ok = state == 'VERIFIED'
                self.localisation_failed = state == 'FAILED'
                self.localisation_fit = event if state in ('VERIFIED', 'REJECTED') else None
                if state == 'FAILED':
                    self.home_locked = False
                self.refresh_localization()
                if self.localisation_ok:
                    self.advance_preview('amcl_ready')
                self.update_auto_buttons()
# 分支 auto_status：自动模式启动/退出的结果。
            elif kind == 'auto_status':
                was_auto = self.auto_mode
                pending_stage = self.preview_pending
                if 'auto_mode' in event:
                    self.auto_mode = bool(event['auto_mode'])
                    self.auto_busy = False
                    if self.auto_mode != was_auto:
                        self.clear_checked_map_pose()
                    if self.auto_mode:
                        # 新一轮启动：板端马上会发 CHECKING，先当作未校验。
                        self.localisation_ok = False
                        self.localisation_failed = False
                        self.localisation_fit = None
                    elif getattr(self, 'localisation_failed', False):
                        # 校验失败退出：保留"定位与地图不符"，别变回可信。
                        pass
                    else:
                        # 人工停车/正常退出：结论作废，下次重新校验。
                        self.localisation_ok = True
                        self.localisation_fit = None
                    if not self.auto_mode and self.preview_pending == 'restore_starting':
                        self.preview_pending = None
                self.auto_text.set(event.get('message', '自动模式状态已更新'))
                # 退出自动模式：清空扫描路线/起终点叠加层，地图恢复干净。
                if was_auto and not self.auto_mode:
                    self.preview_pending = None
                    self.home_locked = False
                    self.clear_scan_overlay()
                    self.start_point_text.set('起点由 AMCL 确定；手点仅供对照')
                if self.offline_pending and 'auto_mode' in event:
                    if pending_stage == 'offline_switch' and not self.auto_mode:
                        self.start_offline_map()
                    elif pending_stage == 'offline_starting' and self.auto_mode:
                        self.preview_pending = 'offline_board'
                        self.auto_text.set('离线扫描 · 等待 AMCL 定位和路线准备…')
                        self.send_messages([dict(type='coverage_cmd', cmd='prepare_offline',
                                                 name=self.offline_pending)])
                    elif pending_stage in ('offline_starting', 'offline_switch'):
                        self.cancel_offline_request()
                self.update_map_buttons()
                # 一键预览链：自动模式起来后，接着发校准。
                if self.auto_mode:
                    self.advance_preview('auto_started')
# 分支 mission_status：任务状态(state/motion_mode/goal/manual_pause 等)，
# 更新自动模式状态、按钮可用性、停车原因。
            elif kind == 'mission_status':
                data = event.get('data', {})
                self.mission_data = data
                self.auto_motion_mode = data.get('motion_mode', 'STOP')
                # 不再用 10 Hz 的任务状态覆盖操作提示文字（会把「预览完成」
                # 「定位未就绪」等关键提示刷成内部英文状态）。
                if self.auto_mode:
                    self.status_text.set('自动导航' if data.get('motion_mode') == 'NAV'
                                         else '自动模式已停车')
                self.update_auto_buttons()
                self.refresh_stop_reason()
# 分支 coverage_status：全屋扫描进度(phase/工作行数/覆盖率/当前段)。
            elif kind == 'coverage_status':
                data = event.get('data', {})
                self.coverage_data = data
                phase = data.get('phase', 'IDLE')
                offline_board = (self.offline_pending and self.preview_pending == 'offline_board' and
                                 data.get('scan_map_name') == self.offline_pending)
                if offline_board and data.get('offline_armed'):
                    self.disconnect(offline=True)
                    continue
                if (self.offline_pending and self.preview_pending == 'offline_board' and
                        (data.get('offline_error') or (offline_board and phase == 'FAILED'))):
                    self.cancel_offline_request()
                    self.auto_text.set(data.get('offline_error') or data.get('detail', '离线路线准备失败'))
                elif offline_board and data.get('offline_preparing') and phase == 'PREPARED':
                    self.auto_text.set('离线路线已规划，正在确认安全链路')
                elif data.get('offline_active'):
                    self.auto_text.set('离线扫描由小车执行，已重连可暂停')
                if 'checkpoint' in data:
                    self.show_scan_checkpoint(data['checkpoint'], data.get('checkpoint_error'))
                if self.preview_pending in ('restore_checking', 'restore_running'):
                    if data.get('restore_error'):
                        self.preview_pending = None
                        self.auto_text.set('续扫未启动 · ' + data['restore_error'])
                    elif phase == 'RESTORED' and self.preview_pending == 'restore_checking':
                        self.preview_pending = None
                        self.home_locked = True
                        self.auto_text.set('已核对地图、扫描范围和当前车位，可继续上次扫描')
                    elif phase == 'RUNNING' and self.preview_pending == 'restore_running':
                        self.preview_pending = None
                        self.auto_text.set('已从当前车位继续上次扫描')
                if (data.get('restore_id') and self.saved_map_info and
                        self.saved_map_info['name'] == data.get('scan_map_name')):
                    polygon = data.get('restore_polygon') or []
                    if polygon != self.scan_polygon:
                        self.scan_polygon = polygon
                        self.draw_saved_map()
                        self.draw_route_canvas()
                # 终态直接把 detail 全句给出（回起点误差/覆盖率），不要截成 40 字的
                # 进度行，否则「未达 80%」「回位偏差」这类关键结论会被截掉。
                terminal = {'COMPLETE': '完成', 'DONE': '完成',
                            'INCOMPLETE': '未达覆盖门槛', 'FAILED': '已中止'}
                if phase in terminal:
                    self.coverage_text.set('全屋扫描：%s · %s' %
                                           (terminal[phase],
                                            str(data.get('detail', ''))[:70]))
                else:
                    self.coverage_text.set(
                        '全屋扫描：%d 条工作行 · %.0f%% · 第 %s/%s 段 · %s' % (
                            data.get('lanes', 0), 100 * float(data.get('coverage', 0)),
                            data.get('current_segment', 0),
                            data.get('total_segments', 0),
                            str(data.get('detail', ''))[:40]))
                if phase == 'PREPARED' and data.get('entry_required') and data.get('home'):
                    entry = data['home']
                    self.start_point_text.set(
                        '圈外出发；计划进圈点 (%.2f, %.2f)，扫描后回此处' %
                        (entry[0], entry[1]))
                elif (phase == 'RUNNING' and data.get('entry_required') and
                      data.get('current_segment', 0) > 0 and data.get('home')):
                    entry = data['home']
                    self.start_point_text.set(
                        '已进圈；扫描终点 (%.2f, %.2f)，朝向 %.0f°' %
                        (entry[0], entry[1], math.degrees(entry[2])))
                if phase == 'FAILED' and self.preview_pending:
                    # 预览链路失败（例如起点/边界/路线生成问题）时必须退出
                    # 等待态，否则「全屋扫描预览」按钮会一直灰着。
                    self.preview_pending = None
                    self.auto_text.set('全屋扫描预览失败：' +
                                       str(data.get('detail', ''))[:80])
                # 全屋扫描路线 + 起终点：用于地图预览。
                # route 含末尾 home（闭环），home 单独画终点标记。
                # 退出自动模式后忽略残留的 route，避免清掉的路线又被画回来。
                if not self.auto_mode:
                    new_route, new_home = [], None
                    entry_path, return_path, entry_point = [], [], None
                else:
                    new_route = data.get('route') or []
                    entry_path = data.get('entry_path') or []
                    return_path = data.get('return_path') or []
                    entry_point = data.get('home') if data.get('entry_required') and \
                        phase in ('PREPARED', 'RESTORED', 'RUNNING', 'PAUSED', 'RETURNING') else None
                    show_finish = (phase in ('PREPARED', 'RESTORED', 'RUNNING', 'PAUSED',
                                            'RETURNING', 'COMPLETE', 'INCOMPLETE') and
                                   (not data.get('entry_required') or
                                    data.get('current_segment', 0) > 0))
                    new_home = data.get('home') if show_finish else None
                if new_route != self.coverage_route or \
                        new_home != self.coverage_home_point or \
                        entry_path != self.coverage_entry_path or \
                        return_path != self.coverage_return_path or \
                        entry_point != self.coverage_entry_point:
                    self.coverage_route = new_route
                    self.coverage_home_point = list(new_home) if new_home else None
                    self.coverage_entry_path = entry_path
                    self.coverage_return_path = return_path
                    self.coverage_entry_point = entry_point
                    self.draw_route_canvas()
                    self.draw_saved_map()
                self.update_auto_buttons()
                self.refresh_stop_reason()
                if (self.preview_pending == 'locking_home' and
                        str(data.get('detail', '')).startswith('已锁定起点')):
                    self.advance_preview('home_locked')
                # 一键预览链：工作行已生成（路线已画好）→ 预览完成。
                if phase == 'PREPARED':
                    self.advance_preview('prepared')
# 分支 yaw_status：起点锁定进度（原三级方向校准节点，现仅由板端上报状态）；
# DONE 时锁定 home 标志。
            elif kind == 'yaw_status':
                data = event.get('data', {})
                self.yaw_data = data
                phase = data.get('phase', 'IDLE')
                conf = data.get('confidence')
                extra = (' · 得分 %s' % conf) if conf is not None else ''
                self.yaw_status_text.set('扫描起点锁定：%s%s' % (
                    {'SCANNING': '正在确定起点', 'DONE': '已锁定',
                     'FAILED': '锁定失败', 'IDLE': '未开始'}.get(phase, phase),
                    (' · ' + str(data.get('detail', ''))[:26])
                    if data.get('detail') else ''))
                if phase == 'DONE':
                    self.home_locked = True
                    # 地图上展示锁定后的真实起点和车头，而不是继续显示
                    # 默认的 0° 箭头。
                    corrected = data.get('result_pose')
                    if (isinstance(corrected, (list, tuple)) and len(corrected) >= 3 and
                            all(isinstance(value, (int, float)) and math.isfinite(value)
                                for value in corrected[:3])):
                        self.saved_plan_start = [float(corrected[0]), float(corrected[1])]
                        self.initial_heading.set(math.degrees(float(corrected[2])))
                        self.start_point_text.set('锁定起点：(%.2f, %.2f) · 车头 %.0f°' %
                                                  (corrected[0], corrected[1],
                                                   math.degrees(float(corrected[2]))))
                        self.draw_saved_map()
                    # 一键预览链：起点锁定后，接着发准备扫描。
                    self.advance_preview('calibrated')
                self.update_auto_buttons()
# 分支 relocalize_status：板端整圈定位恢复状态，仅用于停车原因判断；
# 入口按钮已移除（由三级方向校准取代），因此只缓存数据不更新界面文字。
            elif kind == 'relocalize_status':
                self.recovery_data = event.get('data', {})
                self.update_auto_buttons()
                self.refresh_stop_reason()
# 分支 gate_status：安全链路健康状态(healthy/reason)，决定能否解锁开始路线。
            elif kind == 'gate_status':
                self.auto_gate_ready = bool(event.get('healthy'))
                self.auto_gate_reason = str(event.get('reason', '安全链路未知'))
                self.auto_map_state = event.get('map_state')
                # 车位显示不再依赖"行驶中雷达-地图复核"（该复核已关闭：
                # 它会在转弯后卡死）。只要门控给出 map 系位姿，就缓存它；
                # 数据断流超过 2 s 时界面保留最后位置并标注"非实时"，
                # 不再让车位从地图上凭空消失。
                self.use_checked_map_pose = event.get('map_pose') is not None
                active_map = self.coverage_data.get('scan_map_name')
                if (self.auto_mode and self.use_checked_map_pose and
                        self.auto_map_state in ('READY', 'READY_STALE',
                                                'READY_LASER_ONLY') and
                        active_map and event.get('map_pose') is not None):
                    self.checked_map_pose = tuple(event['map_pose'])
                    self.checked_map_pose_at = time.monotonic()
                    self.checked_map_name = active_map
                self.update_auto_buttons()
                self.refresh_stop_reason()
# 分支 actuator_status：板端最终速度输出与判定原因（含 STOP_PC_HEARTBEAT 等）。
            elif kind == 'actuator_status':
                if self.auto_mode:
                    data = event.get('data', {})
                    self.actuator_data = data
                    self.actuator_received_at = time.monotonic()
                    self.auto_output = data.get('output', [0.0, 0.0, 0.0])
                    self.detail_text.set('底盘安全链路：' + str(data.get('reason', '状态未知')))
                    self.refresh_stop_reason()
# 分支 scan：雷达点云，更新点数并重绘雷达。
            elif kind == 'scan':
                self.points = event.get('points', [])
                self.scan_count = len(self.points)
                now = time.monotonic()
                if not self.local or now-self.last_radar_draw >= .25:
                    self.last_radar_draw = now
                    self.scan_text.set('雷达：%d 个有效点' % self.scan_count)
                    self.draw_radar()
# 分支 map_live：实时地图图像（zlib+base64 压缩），
# 校验尺寸与长度后解码成灰度图，更新小车位姿与已观测面积。
            elif kind == 'map_live':
                try:
                    width, height = int(event['width']), int(event['height'])
                    if width <= 0 or height <= 0 or width*height > 2000000:
                        raise ValueError('尺寸异常')
                    raw = zlib.decompress(base64.b64decode(event['pixels_zlib']))
                    if len(raw) != width*height:
                        raise ValueError('图像数据长度异常')
                    self.live_map = Image.frombytes('L', (width, height), raw)
                    self.live_robot = event.get('robot')
                    self.map_meta = event.get('meta')
                    self.live_map_text = ('%s · 已观测约 %.1f m² · 灰色尚未扫描' %
                        (event.get('source', 'ROS 地图'), float(event.get('known_m2', 0.0))))
                    self.live_map_status.set(self.live_map_text)
                    self.draw_live_map()
                    self.draw_route_canvas()
                except Exception as exc:
                    self.map_text.set('地图：实时图像解码失败：' + str(exc)[:80])
# 分支 wifi：显示小车 Wi-Fi 名称、信号强度(dBm)与链路是否确认。
            elif kind == 'wifi':
                if self.local:
                    continue
                ssid = event.get('ssid') or ''
                dbm = event.get('dbm')
                if ssid:
                    if not event.get('link_confirmed'):
                        self.wifi_text.set('小车 Wi-Fi：%s · 无线链路暂未确认，控制台会持续重试' % ssid)
                    elif dbm is None:
                        self.wifi_text.set('小车 Wi-Fi：%s · 已连接 · 网卡未提供可信信号强度' % ssid)
                    else:
                        quality = '较弱' if dbm < -70 else '正常'
                        self.wifi_text.set('小车 Wi-Fi：%s · %s dBm · %s' %
                                           (ssid, dbm, quality))
                else:
                    self.wifi_text.set('小车 Wi-Fi：信号暂时不可用，正在等待恢复')
# 分支 patrol_check：巡航条件检查结果。
            elif kind == 'patrol_check':
                self.auto_text.set('巡航检查：' + event.get('message', '无结果'))
# 分支 amcl：AMCL 定位结果，记录时间戳、刷新定位卡片/画布/按钮/停车原因。
            elif kind == 'amcl':
                self.amcl_pose = event
                self.amcl_received_at = time.monotonic()
                self.refresh_localization()
                self.draw_route_canvas()
                self.draw_saved_map()
                self.update_auto_buttons()
                self.refresh_stop_reason()
                self.advance_preview('amcl_ready')
# 分支 route：当前 A* 路线的路径点。
            elif kind == 'route':
                self.route_points = event.get('points', [])
                self.route_text.set('当前 A* 路线：%d 个路径点' % len(self.route_points))
                self.draw_route_canvas()
                self.draw_saved_map()
            elif kind == 'route_obstacles':
                self.route_obstacles_at = time.monotonic()
                points = event.get('data', {}).get('points', [])
                if points != self.route_obstacle_points:
                    self.route_obstacle_points = points
                    self.draw_route_canvas()
                    self.draw_saved_map()
            elif kind == 'point_nav_status':
                self.nav_data = event.get('data', {})
                phase = self.nav_data.get('phase', '未知')
                remaining = self.nav_data.get('countdown')
                self.route_text.set('扫描路线：%s · 第 %s 版%s' % (
                    phase, self.nav_data.get('plan_revision', '-'),
                    (' · 剩余 %.1f 秒' % remaining)
                    if isinstance(remaining, (int, float)) else ''))
                self.refresh_stop_reason()
            elif kind == 'depth_state':
                self.depth_data = event.get('data', {})
                # 当前 launch 是 use_depth=false：深度节点只作诊断，不参与判停。
                # 以前这里写「自动路线停车」，与实际行为相反（路线不会因深度停）。
                if self.depth_data.get('usable'):
                    self.camera_text.set(
                        '深度低障碍检测正常 · %d 个有效点（仅诊断，判停靠雷达+小鸡视觉）' %
                        self.depth_data.get('count', 0))
                else:
                    self.camera_text.set(
                        '深度低障碍检测未就绪：%s（仅诊断，不影响自动路线）' %
                        self.depth_data.get('reason', '未知'))
# 分支 target：目标点。
            elif kind == 'target':
                self.route_target = event.get('point')
                self.draw_route_canvas()
# 分支 lanes：全屋覆盖工作行（预留显示），更新蓝色线段。
            elif kind == 'lanes':
                self.lane_segments = event.get('segments', [])
                self.cover_text.set('已生成 %d 条覆盖工作行' % len(self.lane_segments))
                self.draw_route_canvas()
# 分支 patrol_status：覆盖进度(百分比/轮次/工作行)，目前仅显示。
            elif kind == 'patrol_status':
                data = event.get('data', {})
                self.cover_text.set('覆盖 %.1f%% · 第 %s 轮 · 工作行 %s' %
                    (float(data.get('coverage_percent', 0)), data.get('cycle', '-'),
                     data.get('lane') or '-'))
                self.auto_text.set('巡航：' + str(data.get('state', '状态未知'))[:100])
# 分支 camera：接收板端 JPEG，并按摄像头区域大小等比缩放。
            elif kind == 'camera':
                if self.camera_request == 'stop':
                    continue
                try:
                    raw = base64.b64decode(event['jpeg'])
                    self.camera_frame = Image.open(io.BytesIO(raw)).convert('RGB')
                    if self.camera_off:
                        self.camera_off = False
                        self.update_camera_buttons()
                    self.draw_camera_view()
                    self.camera_text.set('摄像头：实时画面')
                except Exception as exc:
                    self.camera_text.set('摄像头画面解码失败：' + str(exc)[:70])
# 分支 status：板端周期性状态。手动模式据此判定 可遥控/控制被占用/等待底盘/
# 底盘反馈中断/等待雷达；自动模式则由板端安全链路控制，这里只记 odom_age。
            elif kind == 'status':
                self.odom_age = event.get('odom_age')
                self.refresh_stop_reason()
                if event.get('auto_mode'):
                    self.control_ready = False
                    self.detail_text.set('扫描行驶由板端安全链路控制；按 R 可暂停')
                    continue
                self.control_ready = bool(event.get('control_ready'))
                others = event.get('other_publishers') or []
                if others:
                    self.status_text.set('控制被占用')
                    self.detail_text.set('其他速度发布者：' + ', '.join(others))
                elif not event.get('driver_ready'):
                    self.status_text.set('等待底盘')
                    self.detail_text.set('底盘驱动未连接到 /cmd_vel')
                elif self.odom_age is None or self.odom_age > 1.0:
                    self.status_text.set('底盘反馈中断')
                    self.detail_text.set('里程计无数据，已锁定运动')
                elif not self.control_ready:
                    self.status_text.set('等待雷达')
                    self.detail_text.set('雷达数据未到达，运动已锁定')
                else:
                    self.status_text.set('可遥控')
                    self.detail_text.set('按住 W/A/S/D 行驶，松开或按 R 停车')
                age = event.get('camera_age')
                if (self.camera_request is None and not self.camera_off and
                        self.camera_frame is not None and (age is None or age > 2.0)):
                    self.camera_text.set('摄像头：尚无画面')
            elif kind == 'camera_status':
                self.camera_request = None
                state = event.get('state')
                if state == 'off':
                    self.clear_camera_view(closed=True)
                elif state == 'ready' and self.camera_frame is None:
                    self.camera_text.set('摄像头：驱动已启动，等待画面')
                elif state == 'error':
                    self.camera_text.set(event.get('message', '摄像头操作失败'))
                self.update_camera_buttons()
# 分支 map_status：建图运行状态变化；停止时把实时地图定格为「本次建图快照」。
            elif kind == 'map_status':
                if 'running' in event:
                    self.map_running = bool(event['running'])
                    if not self.map_running and self.live_map is not None:
                        self.live_map_text = '实时地图：已停止更新（本次建图快照）'
                        self.live_map_status.set(self.live_map_text)
                message = event.get('message', '状态已更新')
                saved_name = event.get('saved_name')
                if not saved_name:
                    match = re.match(r'^地图已保存：([A-Za-z0-9_-]+)', message)
                    saved_name = match.group(1) if match else None
                if saved_name:
                    self.map_choice.set(saved_name)
                    self.pending_map_save = False
                    requests = [{'type': 'map_list'}]
                    if not self.saved_map_info or self.saved_map_info['name'] != saved_name:
                        self.pending_inline_map_name = saved_name
                        requests.append({'type': 'map_view', 'name': saved_name})
                    self.send_messages(requests)
                elif message.startswith('地图操作失败'):
                    self.pending_map_save = False
                    if self.map_view_pending:
                        self.map_view_pending = None
                        self.start_point_text.set(message)
                self.map_text.set('地图：' + message)
                self.update_map_buttons()
# 分支 map_image：保存后的地图直接更新下方预览；手动查看才打开弹窗。
            elif kind == 'map_image':
                viewing = (self.map_view_pending and
                           event.get('name') == self.map_view_pending[0])
                if viewing:
                    self.map_view_pending = None
                try:
                    inline = (event.get('saved') or self.pending_map_save or
                              event.get('name') == self.pending_inline_map_name)
                    self.show_map(event, open_window=not inline)
                    if viewing:
                        self.start_point_text.set('地图已打开；AMCL 将自动确定起点')
                    if inline:
                        self.pending_map_save = False
                        self.pending_inline_map_name = None
                except Exception as exc:
                    self.map_text.set('地图：接收或显示失败：' + str(exc)[:100])
                    if viewing:
                        self.start_point_text.set('地图接收或显示失败，请重试')
            elif kind == 'scan_region_saved':
                self.scan_uploading = False
                if self.saved_map_info and event['name'] == self.saved_map_info['name']:
                    self.scan_polygon = event['polygon']
                    self.scan_draft = []
                    self.draw_saved_map()
                    self.draw_route_canvas()
                self.map_choice.set(event['name'])
                self.plan_preview_text.set('扫描范围已保存到小车（%s）；点“全屋扫描预览”生成新路线' %
                                           event['name'])
                self.update_scan_brush_buttons()
            elif kind == 'scan_region_failed':
                self.scan_uploading = False
                self.plan_preview_text.set('保存失败，原扫描范围未改变：' + event['message'])
                self.update_scan_brush_buttons()
# 分支 warning/error：记录到连接日志并显示在状态条。
            elif kind in ('warning', 'error'):
                self.last_connection_error = event.get('message', kind)[:180]
                if event.get('code') == 'CONTROL_BUSY':
                    self.control_busy = True
                self.connection_logger.info('%s: %s', kind, self.last_connection_error)
                self.detail_text.set(self.last_connection_error)
                if kind == 'error':
                    self.status_text.set('连接失败')
# 分支 closed：SSH 连接关闭。清空全部传感器/自动状态与按键，
# 若当时处于自动模式则提示「板端心跳超时停车、恢复后继续」，并安排重连。
            elif kind == 'closed':
                self.bridge_closed()
        self.root.after(50, self.pump)

    def bridge_closed(self, reason=None):
        was_connected = self.connected
        offline_active = bool(self.coverage_data.get('offline_active'))
        if was_connected and self.auto_mode:
            self.scan_reconnect_pending = True
        if reason:
            self.last_connection_error = reason
        return_code = self.process.poll() if self.process is not None else None
        online_for = (round(time.monotonic()-self.last_hello_at, 1)
                      if self.last_hello_at is not None else None)
        self.connection_logger.info('SSH bridge closed; code=%s online_seconds=%s error=%s',
                                    return_code, online_for, self.last_connection_error)
        self.connected = False
        self.connecting = False
        self.control_ready = False
        self.auto_gate_ready = False
        self.auto_busy = False
        self.auto_output = [0.0, 0.0, 0.0]
        self.amcl_pose = None
        self.odom_age = None
        self.amcl_received_at = 0.0
        self.clear_checked_map_pose()
        self.actuator_data = {}
        self.actuator_received_at = None
        self.recovery_data = {}
        self.nav_data = {}
        self.depth_data = {}
        self.route_obstacle_points = []
        self.pending_navigation = None
        self.preview_pending = None
        self.coverage_data = {}
        self.offline_pending = None
        self.saved_scan = None
        self.checkpoint_text.set('')
        self.clear_drive_input()
        if self.map_view_pending:
            self.start_point_text.set('连接中断，未收到地图，请重连后再试')
        self.map_view_pending = None
        self.pending_inline_map_name = None
        self.pending_map_save = False
        output = self.ssh_output
        self.ssh_output = None
        self.process = None
        self.generation += 1
        if output is not None:
            output.close(abort=True)
        self.connect_button.configure(state='normal')
        self.status_text.set('控制端已占用' if self.control_busy else
                             '连接中断，正在重试' if was_connected else '连接不稳定')
        if reason:
            self.detail_text.set(reason + '，正在自动重连')
        elif 'banner exchange' in self.last_connection_error:
            self.detail_text.set('SSH 登录无响应；请检查小车 IP 和局域网连接')
        elif not self.last_connection_error:
            self.detail_text.set('本机控制进程已关闭，正在重试' if self.local else
                                 'SSH 连接已关闭；请检查小车 IP 和电源')
        self.motion_text.set('已停车')
        self.clear_sensor_view()
        self.clear_camera_view()
        self.map_running = False
        self.live_map = None
        self.live_robot = None
        self.map_meta = None
        self.route_points = []
        self.lane_segments = []
        self.route_target = None
        self.coverage_route = []
        self.coverage_home_point = None
        self.map_text.set('地图：连接已断开')
        if not self.local:
            self.wifi_text.set('小车 Wi-Fi：连接中断，等待重连')
        if was_connected and self.auto_mode:
            self.auto_text.set(
                '控制台连接中断；离线扫描由小车执行，重连后查看状态'
                if offline_active else
                '连接中断，板端心跳超时停车；正在重新连接')
        self.refresh_stop_reason()
        self.update_map_buttons()
        self.set_view('radar')
        if not self.control_busy:
            self.schedule_reconnect()

# 清空雷达视图（断线时调用）。
    def clear_sensor_view(self):
        self.points = []
        self.scan_count = 0
        self.scan_text.set('雷达：连接已断开')
        self.draw_radar()

    def draw_camera_view(self):
        canvas = self.camera_view
        width, height = canvas.winfo_width(), canvas.winfo_height()
        canvas.coords(self.camera_placeholder, width / 2, height / 2)
        if self.camera_frame is None:
            canvas.itemconfigure(self.camera_picture, image='')
            canvas.itemconfigure(self.camera_placeholder, state='normal',
                                 text='点击“启用相机”查看实时画面' if self.camera_off
                                 else '连接小车后点击“启用相机”')
            self.camera_image = None
        elif min(width, height) >= 4:
            frame_width, frame_height = self.camera_frame.size
            scale = min((width - 2) / frame_width, (height - 2) / frame_height)
            size = (max(1, round(frame_width * scale)),
                    max(1, round(frame_height * scale)))
            photo = self.camera_frame.resize(size, RESAMPLING.LANCZOS)
            self.camera_image = ImageTk.PhotoImage(photo)
            canvas.coords(self.camera_picture, width / 2, height / 2)
            canvas.itemconfigure(self.camera_picture, image=self.camera_image)
            canvas.itemconfigure(self.camera_placeholder, state='hidden')

    def clear_camera_view(self, closed=False):
        self.camera_frame = None
        self.camera_off = closed
        self.camera_request = None
        self.draw_camera_view()
        self.camera_text.set('摄像头：已关闭' if closed else
                             '摄像头：连接小车后可手动启用')

# 取消已排队的重连任务。
    def cancel_reconnect(self):
        if self.reconnect_job is not None:
            self.root.after_cancel(self.reconnect_job)
            self.reconnect_job = None

# 安排退避重连：间隔从 5 秒起每次翻倍，封顶 30 秒。
    def schedule_reconnect(self):
        if self.reconnect_job is not None or self.connected or self.connecting:
            return
        delay = self.reconnect_delay_ms
        self.reconnect_delay_ms = min(delay * 2, 30000)
        self.reconnect_job = self.root.after(delay, self.retry_connect)

# 重连回调：若仍未连接且无进行中的连接，则重新发起 connect。
    def retry_connect(self):
        self.reconnect_job = None
        if not self.connected and not self.connecting and self.process is None:
            self.connect()

# 根据连接状态/建图状态/自动模式，统一更新建图按钮与导航按钮的可用性。
    def update_map_buttons(self):
        start_enabled = self.connected and not self.map_running and not self.auto_mode
        self.map_buttons['map_start'].configure(
            state='normal' if start_enabled else 'disabled')
        for action in ('map_save', 'map_stop'):
            enabled = self.connected and self.map_running
            self.map_buttons[action].configure(
                state='normal' if enabled else 'disabled',
                bg=BLUE if enabled and action == 'map_save' else
                   SECONDARY if enabled else DISABLED_BG)
        self.update_auto_buttons()

    def update_camera_buttons(self):
        ready = self.connected and not self.camera_request and not self.auto_busy
        self.camera_button.configure(state='normal' if ready else 'disabled')
        self.camera_stop_button.configure(
            state='normal' if ready and not self.auto_mode and not self.camera_off
            else 'disabled')

# 更新六个自动模式按钮的 enabled 状态，规则体现安全前置条件：
# start 需已选地图且未建图；route_start 需定位可信、安全链路就绪、已选终点且无暂停目标；
# continue 需存在被人工暂停的未完成目标；定位恢复按钮需自动模式、无任务、定位不可靠。
    def update_auto_buttons(self):
        if not hasattr(self, 'auto_buttons'):
            return
        self.update_camera_buttons()
        self.scan_map_picker.configure(state='disabled' if self.offline_pending else 'readonly')
        ready = self.connected and not self.auto_busy and not self.offline_pending
        amcl_ok = self.amcl_ready()
        paused_goal = bool(self.mission_data.get('goal') and
                           self.mission_data.get('manual_pause') and
                           not self.mission_data.get('completed'))
        cov_phase = self.coverage_data.get('phase')
        amcl_ok = self.amcl_ready()
        states = {
            # AMCL 直接提供起点和朝向，手点位置只作可选参考。
            'preview': ready and self.saved_map_info is not None and
                       not self.preview_pending and not self.map_running,
            # 开始扫描只要求路线和 AMCL 起点已准备好。板端安全门负责
            # 在雷达/定位/底盘暂未就绪时保持零速，恢复后再行驶。
            'scan_start': ready and self.auto_mode and amcl_ok and
                          self.auto_gate_reason != 'WAIT_MAP_LOCALISATION' and
                          not self.recovery_data.get('active') and
                          cov_phase == 'PREPARED',
            'scan_offline': ready and bool(self.map_choice.get()) and not self.preview_pending and
                            not self.map_running and not self.scan_uploading and
                            not self.recovery_data.get('active') and
                            (not self.auto_mode or
                             cov_phase not in ('RUNNING', 'RETURNING', 'PAUSED')),
            'pause': self.connected and self.auto_mode and (
                self.offline_pending or cov_phase in ('RUNNING', 'RETURNING', 'PAUSED')),
            'scan_resume': ready and self.auto_mode and cov_phase == 'PAUSED',
            'abort_home': ready and self.auto_mode and self.home_locked and
                          cov_phase in ('RUNNING', 'PAUSED', 'FAILED', 'COMPLETE'),
            # 退出不受 auto_busy 限制：即使上次退出卡住也能再点（幂等），
            # 否则一旦板端没回 auto_status，按钮永久变灰就退不出自动模式。
            'stop': self.connected and self.auto_mode,
        }
        for action, button in self.auto_buttons.items():
            primary = action in ('scan_start', 'scan_resume')
            button.configure(state='normal' if states[action] else 'disabled',
                             bg=BLUE if states[action] and primary else
                                SECONDARY if states[action] else DISABLED_BG,
                             fg='#FFFFFF' if states[action] and primary
                                else SKY_900)
        can_check = (ready and self.saved_scan and not self.preview_pending and
                     not self.map_running and cov_phase not in ('RUNNING', 'RETURNING', 'PAUSED'))
        confirmed = (self.auto_mode and cov_phase == 'RESTORED' and
                     self.saved_scan and
                     self.coverage_data.get('restore_id') == self.saved_scan['id'] and
                     not self.coverage_data.get('restore_error'))
        self.checkpoint_button.configure(
            text='继续上次扫描' if confirmed else '核对上次扫描',
            state='normal' if can_check and (not confirmed or amcl_ok) else 'disabled')
        self.update_scan_brush_buttons()

    def show_scan_checkpoint(self, data, error=None):
        self.saved_scan = data
        if data:
            saved = time.strftime('%m-%d %H:%M', time.localtime(data['saved_at']))
            detail = '上次进度 · %s · %s · 第 %d/%d 段 · 已覆盖 %.0f%%' % (
                data['map_name'], saved, data['index'] + 1, data['total'],
                data['coverage'] * 100)
        else:
            detail = ''
        self.checkpoint_text.set(' · '.join(part for part in (detail, error) if part))
        if self.scan_reconnect_pending:
            self.scan_reconnect_pending = False
            if data:
                self.auto_text.set('已重新连接；请点「核对上次扫描」确认后继续')
            elif error:
                self.auto_text.set('已重新连接；读取上次进度失败，请重新连接后核对')
            else:
                self.auto_text.set('已重新连接；没有可续扫的进度，请重新预览')
        self.update_auto_buttons()

    def checkpoint_action(self):
        if not self.connected or not self.saved_scan or self.preview_pending:
            return
        name = self.saved_scan['map_name']
        token = self.saved_scan['id']
        phase = self.coverage_data.get('phase')
        if phase in ('RUNNING', 'RETURNING', 'PAUSED') or self.map_running:
            return
        self.checkpoint_requested_at = time.monotonic()
        if (self.auto_mode and phase == 'RESTORED' and
                self.coverage_data.get('restore_id') == token and
                not self.coverage_data.get('restore_error')):
            if not self.amcl_ready():
                self.auto_text.set('等待 AMCL 确认当前车位')
                return
            self.preview_pending = 'restore_running'
            self.send_messages([dict(type='coverage_cmd', cmd='continue_saved', id=token)])
        else:
            self.map_choice.set(name)
            self.pending_inline_map_name = name
            messages = [dict(type='map_view', name=name)]
            if self.auto_mode:
                self.preview_pending = 'restore_locating'
            else:
                self.amcl_pose = None
                self.amcl_received_at = 0.
                self.preview_pending = 'restore_starting'
                messages.append(dict(type='auto_start', name=name))
            self.auto_text.set('正在核对上次进度及当前 AMCL 车位')
            if self.send_messages(messages) and self.auto_mode:
                self.advance_preview('amcl_ready')
        self.update_auto_buttons()

# 把一组 JSON 指令写入 SSH 管道；失败时解除锁定并提示。
    def send_messages(self, messages, *, urgent=False):
        if self.ssh_output is not None and self.ssh_output.submit(messages, urgent=urgent):
            return True
        self.auto_busy = False
        self.pending_navigation = None
        self.preview_pending = None
        self.offline_pending = None
        self.auto_text.set('连接已断开；板端心跳超时会停车')
        return False

# 清空地图上所有扫描/导航叠加层（退出自动模式或断线时调用），
# 避免退出后仍残留橙色弓字路线、绿色起终点等标记。
    def clear_scan_overlay(self):
        changed = bool(self.coverage_route or self.coverage_home_point or
                       self.coverage_entry_path or self.coverage_return_path or
                       self.coverage_entry_point or self.route_points or
                       self.lane_segments or self.route_target)
        self.coverage_route = []
        self.coverage_home_point = None
        self.coverage_entry_path = []
        self.coverage_return_path = []
        self.coverage_entry_point = None
        self.route_points = []
        self.lane_segments = []
        self.route_target = None
        self.draw_route_canvas()
        self.draw_saved_map()
        return changed

# 一键预览的异步链推进：AMCL 可信后锁定实际车位，再生成路线。
# stage: 'auto_started' / 'amcl_ready' / 'prepared'
    def advance_preview(self, stage):
        if not self.preview_pending:
            return
        if stage == 'auto_started' and self.preview_pending == 'restore_starting':
            self.preview_pending = 'restore_locating'
            self.advance_preview('amcl_ready')
            return
        if (stage == 'amcl_ready' and self.preview_pending == 'restore_locating' and
                self.saved_scan and self.amcl_ready() and self.saved_map_info and
                self.saved_map_info['name'] == self.saved_scan['map_name']):
            self.preview_pending = 'restore_checking'
            self.send_messages([dict(type='coverage_cmd', cmd='check_saved',
                                     id=self.saved_scan['id'])])
            return
        if stage == 'auto_started' and self.preview_pending == 'starting':
            self.preview_pending = 'locating'
            self.auto_text.set('全屋扫描预览：等待 AMCL 确认当前位置和朝向…')
            self.advance_preview('amcl_ready')
        elif stage == 'amcl_ready' and self.preview_pending == 'locating' and self.amcl_ready():
            pose = self.amcl_pose
            home = [pose['x'], pose['y'], pose['yaw']]
            self.initial_heading.set(math.degrees(home[2]))
            self.start_point_text.set('AMCL 起点：(%.2f, %.2f) · 车头 %.0f°' %
                                      (home[0], home[1], math.degrees(home[2])))
            self.draw_saved_map()
            self.preview_pending = 'locking_home'
            self.auto_text.set('AMCL 位姿已可信；正在锁定扫描起点…')
            self.send_messages([dict(type='coverage_home', pose=home)])
        elif stage == 'home_locked' and self.preview_pending == 'locking_home':
            self.home_locked = True
            self.preview_pending = 'preparing'
            self.auto_text.set('AMCL 位姿已可信；正在生成扫描路线…')
            self.send_messages([{'type': 'point_resume'},
                                dict(type='coverage_cmd', cmd='prepare')])
        elif stage == 'prepared' and self.preview_pending == 'preparing':
            # 工作行已生成 → 路线已由 coverage_status 分支画好，链条完成。
            self.preview_pending = None
            self.auto_busy = False
            self.auto_text.set('全屋扫描预览完成：路线已显示，点「全屋扫描开始」行驶')

    def cancel_offline_request(self):
        self.offline_pending = None
        if self.preview_pending and self.preview_pending.startswith('offline_'):
            self.preview_pending = None

    def take_scan_draft(self, name):
        """取走当前地图上还没保存的红色画笔范围，随启动指令交给板端。

        返回 (ok, region)。ok 为 False 表示画笔属于另一张地图，调用方应
        中止启动；否则板端会按整张地图规划、路线跑到红色边界外面。
        """
        if self.auto_mode or len(self.scan_draft) < 3:
            return True, None
        if not self.saved_map_info or self.saved_map_info.get('name') != name:
            self.auto_text.set('红色扫描范围不属于 %s，请先保存或撤销后再开始' % name)
            return False, None
        region = [list(point) for point in self.scan_draft]
        self.scan_polygon = [tuple(point) for point in self.scan_draft]
        self.scan_draft = []
        self.update_scan_brush_buttons()
        self.draw_saved_map()
        return True, region

    def start_offline_map(self):
        name = self.offline_pending
        ok, region = self.take_scan_draft(name)
        if not ok:
            self.offline_pending = None
            self.preview_pending = None
            self.update_auto_buttons()
            return
        start = dict(type='auto_start', name=name)
        if region:
            start['region'] = region
        self.preview_pending = 'offline_starting'
        self.coverage_data = {}
        self.amcl_pose = None
        self.amcl_received_at = 0.
        self.home_locked = False
        self.pending_inline_map_name = name
        self.auto_text.set('离线扫描 · 正在载入 %s 并启动 AMCL…' % name)
        self.send_messages([dict(type='map_view', name=name), start])

# 处理自动模式按钮的点击，组装对应的 JSON 指令写入 SSH。
    def auto_action(self, action, pose_hint=None):
        if not self.connected or self.process is None:
            self.auto_text.set('请先连接小车')
            return
        if self.offline_pending and action not in ('pause', 'stop'):
            return
        messages = []

        if action == 'preview':
            # 一键预览：启动 AMCL → 可信后锁定起点 → 生成扫描路线。
            # AMCL 常驻后台，不再单独放一个定位按钮。
            if not self.auto_mode:
                # 地图名以下拉框手动选中的为准；若下拉框为空则用已打开地图兜底。
                name = self.map_choice.get() or (
                    self.saved_map_info['name'] if self.saved_map_info else '')
                if not name:
                    self.auto_text.set('请先在「扫描地图」下拉框选择地图')
                    return
                ok, region = self.take_scan_draft(name)
                if not ok:
                    return
                start = {'type': 'auto_start', 'name': name}
                if pose_hint is not None:
                    start['pose_hint'] = pose_hint
                if region:
                    start['region'] = region
                messages.append(start)
                self.auto_busy = True
                self.auto_busy_since = time.monotonic()
                self.amcl_pose = None
                self.home_locked = False
                self.preview_pending = 'starting'
                self.auto_text.set('全屋扫描预览：正在启动 AMCL 定位（小车保持停车）…')
            else:
                # 路线已按当前 AMCL 起点生成并闭环（末尾就是 home）。
                # 此时再预览会重新锁 home，把"起/终点"改到路线外面，
                # 最后一段还会判 HOME_MISMATCH。要换起点请先退出自动模式。
                if self.coverage_data.get('phase') in (
                        'PREPARED', 'RUNNING', 'RETURNING', 'PAUSED'):
                    self.auto_text.set(
                        '路线已生成且起/终点已锁定；如需重新开始请先「退出自动模式」')
                    return
                self.preview_pending = 'locating'
                self.auto_text.set('全屋扫描预览：等待 AMCL 确认当前位置和朝向…')
                self.advance_preview('amcl_ready')
        elif action == 'scan_offline':
            name = self.map_choice.get()
            if not name:
                self.auto_text.set('请先选择离线扫描使用的已保存地图')
                return
            if (self.auto_busy or self.preview_pending or self.map_running or self.scan_uploading or
                    (self.auto_mode and self.coverage_data.get('phase') in
                     ('RUNNING', 'RETURNING', 'PAUSED'))):
                return
            self.offline_pending = name
            self.offline_requested_at = time.monotonic()
            if self.auto_mode:
                self.preview_pending = 'offline_switch'
                self.auto_text.set('正在停止现有定位，再加载 %s' % name)
                self.send_messages([{'type': 'auto_stop'}])
            else:
                self.start_offline_map()
            self.update_auto_buttons()
            return
        elif action == 'scan_start':
            if self.auto_gate_reason == 'WAIT_MAP_LOCALISATION':
                self.auto_text.set('板端仍在校验车位，保持停车')
                return
            if not self.amcl_ready():
                age = (time.monotonic() - self.amcl_received_at
                       if self.amcl_received_at else None)
                if age is not None and age > 1.5:
                    self.auto_text.set(
                        'AMCL 数据 %.1f 秒未更新，稍等 1 秒再点「全屋扫描开始」' % age)
                else:
                    self.auto_text.set('AMCL 定位未就绪，保持停车')
                return
            if self.coverage_data.get('phase') != 'PREPARED':
                self.auto_text.set('请先点「全屋扫描预览」生成路线')
                return
            messages.append({'type': 'point_resume'})
            messages.append(dict(type='coverage_cmd', cmd='start'))
            self.auto_text.set('全屋扫描已启动；板端安全门就绪后行驶' if
                               not self.auto_gate_ready else '全屋扫描已开始')
        elif action == 'scan_resume':
            messages.append(dict(type='coverage_cmd', cmd='resume'))
            messages.append({'type': 'point_resume'})
            self.auto_text.set('继续扫描')
        elif action == 'abort_home':
            messages.append(dict(type='coverage_cmd', cmd='abort_home'))
            self.auto_text.set('中止扫描，返回扫描起点')
        elif action == 'pause':
            self.cancel_offline_request()
            messages.append({'type': 'point_pause'})
            messages.append(dict(type='coverage_cmd', cmd='pause'))
            self.pending_navigation = None
            self.auto_busy = False
            self.auto_text.set('已请求暂停并停车')
        else:
            self.cancel_offline_request()
            messages.append({'type': 'auto_stop'})
            self.auto_busy = True
            self.auto_busy_since = time.monotonic()
            self.auto_text.set('正在退出自动模式并停车…')
        self.send_messages(messages, urgent=action in ('pause', 'stop'))
        self.update_auto_buttons()

# 「检查巡航条件」按钮：发 patrol_check，板端返回最新地图与提示。
    def check_patrol(self):
        if not self.connected or self.process is None:
            self.auto_text.set('巡航检查：请先连接小车')
            return
        if self.send_messages([{'type': 'patrol_check'}]):
            self.auto_text.set('巡航检查：正在核对房间地图…')
        else:
            self.auto_text.set('巡航检查：连接已断开')

# 处理建图四个按钮：发 map_start/map_save/map_stop/map_view；
# 建图操作先停手动速度；查看地图只读取图像，不改变自动任务状态。
    def map_action(self, action):
        if not self.connected or self.process is None:
            self.map_text.set('地图：请先连接小车')
            return
        if action != 'map_view' and not self.auto_mode:
            self.emergency_stop()
        if action == 'map_start':
            self.route_map = None
            self.route_meta = None
            self.route_points = []
            self.live_map = None
            self.live_robot = None
            self.live_map_text = '实时地图：等待 Hector 发布 /map'
            self.set_view('map')
        request = {'type': action}
        if action == 'map_view':
            request['name'] = self.map_choice.get()
        if self.send_messages([request]):
            if action == 'map_save':
                self.pending_map_save = True
            self.map_text.set('地图：正在' + {'map_start': '启动建图',
                'map_save': '保存并传回地图', 'map_stop': '停止建图',
                'map_view': '读取地图'}.get(action, '处理') + '…')
        else:
            self.map_text.set('地图：连接已断开')

# 全屋扫描区「打开地图查看」：用当前下拉框选中的地图打开弹窗；
# 点地图只记录一个对照点，扫描起点由 AMCL 自动确定。
    def request_view_map_for_scan(self):
        if not self.connected or self.process is None:
            self.start_point_text.set('请先连接小车')
            return
        name = self.map_choice.get()
        if not name:
            self.start_point_text.set('请先选择扫描地图')
            return
        if self.send_messages([{'type': 'map_view', 'name': name}]):
            self.map_view_pending = (name, time.monotonic())
            self.start_point_text.set('正在向小车读取地图…')
        else:
            self.start_point_text.set('连接中断，未能打开地图')

# 收到已保存地图：校验文件名与大小，解压落盘到 Pictures\Tarkbot Maps\
# (.pgm/.yaml/_preview.png)，裁掉空白边生成预览，
# 记录 origin/resolution 等用于坐标换算，最后弹出地图窗口。
    def show_map(self, event, open_window=True):
        # 只是查看地图，不发任何停车/暂停指令；自动模式的停车由板端安全链路负责。
        name = event.get('name', '')
        if not name or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for ch in name):
            raise ValueError('地图文件名无效')
        raw = zlib.decompress(base64.b64decode(event['pgm_zlib']))
        if len(raw) > 25 * 1024 * 1024:
            raise ValueError('地图文件过大')
        image = Image.open(io.BytesIO(raw)).convert('L')
        image.load()
        home = os.path.expanduser('~')
        pictures = os.path.join(home, 'Pictures')
        folder = LOCAL_MAP_DIR if self.local else os.path.join(
            pictures if os.path.isdir(pictures) else home, 'Tarkbot Maps')
        os.makedirs(folder, exist_ok=True)
        preview_path = os.path.join(folder, name + '_preview.png')
        if not self.local:
            with open(os.path.join(folder, name + '.pgm'), 'wb') as target:
                target.write(raw)
            yaml_text = event.get('yaml', '')
            yaml_text = '\n'.join(('image: ' + name + '.pgm') if line.startswith('image:')
                                  else line for line in yaml_text.splitlines()) + '\n'
            with open(os.path.join(folder, name + '.yaml'), 'w', encoding='utf-8') as target:
                target.write(yaml_text)
        known = ImageChops.difference(image, Image.new('L', image.size, 205)).getbbox()
        if known:
            left, top, right, bottom = known
            margin = 24
            left, top = max(0, left-margin), max(0, top-margin)
            crop = image.crop((left, top, min(image.width, right+margin),
                               min(image.height, bottom+margin)))
        else:
            left, top = 0, 0
            crop = image
        crop.save(preview_path)
        visible_height = max(180, min(600, self.root.winfo_screenheight() - 270))
        visible_width = min(900, self.root.winfo_screenwidth() - 60)
        scale = min(visible_width / crop.width, visible_height / crop.height, 5.0)
        size = (max(1, int(crop.width * scale)), max(1, int(crop.height * scale)))
        display = crop.resize(size, RESAMPLING.NEAREST)
        self.map_image = ImageTk.PhotoImage(display)
        self.saved_image = crop
        self.saved_plan_start = None
        self.saved_plan_goal = None
        self.saved_plan_path = []
        self.initial_pose_sent = False
        self.scan_draft = []
        self.scan_stroke = []
        self.scan_drawing = False
        self.scan_brush_mode = False
        origin = event.get('origin')
        resolution = event.get('resolution')
        if isinstance(origin, list) and len(origin) >= 3 and resolution:
            self.saved_map_info = dict(name=name, origin=origin,
                resolution=float(resolution), full_height=image.height,
                crop_left=left, crop_top=top, display_size=size)
            self.scan_polygon = event.get('scan_polygon') or []
            if 'scan_polygon' not in event:
                region_file = os.path.join(self.region_dir, name + '_scan_region.json')
                try:
                    with open(region_file, 'r', encoding='utf-8') as source:
                        region = json.load(source)
                    if region.get('map_name') == name:
                        self.scan_polygon = region.get('polygon', [])
                except (OSError, ValueError):
                    pass
            if (self.coverage_data.get('restore_id') and
                    self.coverage_data.get('scan_map_name') == name):
                self.scan_polygon = self.coverage_data.get('restore_polygon') or []
            self.route_map = crop
            self.route_meta = [float(origin[0]), float(origin[1]), float(resolution),
                               left, image.height-top, 1, float(origin[2])]
            self.route_points = []
            self.draw_route_canvas()
        else:
            self.saved_map_info = None
            self.scan_polygon = []
        if not open_window:
            self.map_choice.set(name)
            if self.map_window is not None and self.map_window.winfo_exists():
                self.draw_saved_map()
                self.map_file_label.configure(text='地图文件：' + preview_path)
            self.map_text.set('地图：已保存并显示在下方全屋扫描地图：' + name)
            self.update_auto_buttons()
            return
        if self.map_window is None or not self.map_window.winfo_exists():
            self.map_window = tk.Toplevel(self.root)
            self.map_window.configure(bg=BACKGROUND)
            self.map_window.title('夏树科技 · 房间地图')
            self.map_window.geometry('%dx%d' % (min(960, self.root.winfo_screenwidth()-16),
                                                min(870, self.root.winfo_screenheight()-70)))
            self.map_window.protocol('WM_DELETE_WINDOW', self.close_map_window)
            self.map_view = tk.Canvas(self.map_window, bg=PANEL_DARK,
                                      highlightthickness=1,
                                      highlightbackground=BORDER)
            self.map_view.pack(fill='both', expand=True, padx=16, pady=16)
            self.map_view.bind('<Configure>', lambda _e: self.draw_saved_map())
            self.map_view.bind('<Button-1>', self.on_saved_map_click)
            self.map_view.bind('<B1-Motion>', self.on_scan_brush_drag)
            self.map_view.bind('<ButtonRelease-1>', self.on_scan_brush_release)
            preview_controls = tk.Frame(self.map_window, bg=BACKGROUND)
            preview_controls.pack(fill='x', padx=16, pady=(0, 8))
            self.plan_preview_text = tk.StringVar(value='扫描起点由 AMCL 自动确定')
            self.label(preview_controls, '', 10, TEXT,
                       textvariable=self.plan_preview_text).pack(side='left')
            brush_controls = tk.Frame(self.map_window, bg=BACKGROUND)
            brush_controls.pack(fill='x', padx=16, pady=(0, 8))
            self.brush_button = self.ui_button(brush_controls, '画笔圈选扫描范围',
                                               self.toggle_scan_brush, role='primary')
            self.brush_button.pack(side='left', padx=(0, 8))
            self.brush_clear_button = self.ui_button(brush_controls, '撤销本次绘制',
                                                     self.clear_scan_draft)
            self.brush_clear_button.pack(side='left', padx=(0, 8))
            self.brush_save_button = self.ui_button(brush_controls, '保存扫描范围到小车',
                                                    self.save_scan_region, role='primary')
            self.brush_save_button.pack(side='left')
            self.ui_button(brush_controls, '校准 AMCL',
                           self.calibrate_amcl_from_map).pack(side='left', padx=(8, 0))
            self.map_file_label = self.label(self.map_window, '', 10, MUTED)
            self.map_file_label.pack(fill='x', padx=16, pady=(0, 14))
        self.plan_preview_text.set('点实际车位可校准 AMCL；点“画笔圈选”后按住左键描边')
        self.update_scan_brush_buttons()
        self.draw_saved_map()
        self.map_file_label.configure(text='地图文件：' + preview_path)
        self.map_window.lift()
        self.map_text.set('地图：已打开 ' + name + '；原图、配置和预览图已保存')
        self.update_auto_buttons()

# 重绘已保存地图弹窗：叠规划路线、起终点、AMCL 当前车位与朝向箭头。
    def draw_saved_map(self):
        if self.map_window is None or not self.map_window.winfo_exists() or self.map_image is None:
            return
        canvas = self.map_view
        canvas.delete('all')
        width, height = canvas.winfo_width(), canvas.winfo_height()
        shown_w, shown_h = self.map_image.width(), self.map_image.height()
        left, top = (width-shown_w)/2, (height-shown_h)/2
        canvas.create_image(left, top, image=self.map_image, anchor='nw')
        if self.saved_image is None:
            return
        def screen(point):
            pixel = self.map_pixel(point)
            if pixel is None:
                return None
            return (left+pixel[0]*shown_w/self.saved_image.width,
                    top+pixel[1]*shown_h/self.saved_image.height)
        boundary = [screen(p) for p in self.scan_polygon]
        if len(boundary) >= 3 and all(boundary):
            canvas.create_line(*[value for point in boundary for value in point],
                               *boundary[0], fill='#ff6262', width=3)
        draft = [screen(p) for p in self.scan_draft]
        if len(draft) >= 3 and all(draft):
            canvas.create_polygon(*[value for point in draft for value in point],
                                  fill='#ff6262', stipple='gray50',
                                  outline='#ff3030', width=3)
        if len(self.scan_stroke) > 1:
            canvas.create_line(*[value for point in self.scan_stroke for value in point],
                               fill='#ff3030', width=3)
        entry_route = [screen(p) for p in self.coverage_entry_path]
        entry_route = [p for p in entry_route if p]
        if len(entry_route) > 1:
            canvas.create_line(*[v for p in entry_route for v in p],
                               fill='#46d4ef', width=3)
        scan_route = (self.coverage_route[:-1] if self.coverage_return_path
                      else self.coverage_route)
        scan_route = [screen(p) for p in scan_route]
        scan_route = [p for p in scan_route if p]
        if len(scan_route) > 1:
            canvas.create_line(*[v for p in scan_route for v in p],
                               fill='#ff9d3d', width=2, dash=(5, 3))
        return_route = [screen(p) for p in self.coverage_return_path]
        return_route = [p for p in return_route if p]
        if len(return_route) > 1:
            canvas.create_line(*[v for p in return_route for v in p],
                               fill='#3ddc84', width=2, dash=(5, 3))
        if self.coverage_entry_point and not self.coverage_home_point:
            marker = screen(self.coverage_entry_point)
            if marker:
                x, y = marker
                canvas.create_oval(x-7, y-7, x+7, y+7,
                                   fill='#46d4ef', outline='#ffffff')
                canvas.create_text(x, y-14, text='计划进圈点', fill='#46d4ef')
        if self.coverage_home_point:
            marker = screen(self.coverage_home_point)
            if marker:
                x, y = marker
                canvas.create_oval(x-8, y-8, x+8, y+8,
                                   fill='#3ddc84', outline='#ffffff')
                canvas.create_text(x, y-14,
                                   text='终点（进圈点）' if self.coverage_entry_path
                                        else '起/终点', fill='#3ddc84')
        displayed = (self.route_points if self.auto_mode and self.route_points
                     else self.saved_plan_path)
        route = [screen(p) for p in displayed]
        route = [p for p in route if p]
        if len(route) > 1:
            canvas.create_line(*[v for p in route for v in p],
                               fill='#f5c957', width=3)
        for obstacle in self.route_obstacle_points:
            marker = screen(obstacle)
            if marker:
                x, y = marker
                canvas.create_oval(x-5, y-5, x+5, y+5,
                                   fill=RED, outline='#ffffff')
        # 手点位置只是对照用的参考点，不是扫描起点；真正的起/终点固定由
        # AMCL 车位决定。之前这里画成蓝色「起」，会和绿色「起/终点」打架。
        if self.saved_plan_start:
            x, y = screen(self.saved_plan_start)
            canvas.create_oval(x-5, y-5, x+5, y+5, outline=MUTED, width=1)
            canvas.create_text(x+9, y+9, text='参考点', fill=MUTED, anchor='nw')
        pose = self.route_display_pose()
        if pose is not None:
            current = screen(pose[:2])
            if current:
                x, y = current
                heading = pose[2]-self.saved_map_info['origin'][2]
                stale = self.displayed_pose_is_stale()
                color = AMBER if stale else MAP_BLUE if self.amcl_ready() else RED
                canvas.create_oval(x-8, y-8, x+8, y+8, fill='' if stale else color,
                                   outline=color if stale else TEXT, width=2)
                canvas.create_line(x, y, x+27*math.cos(heading),
                                   y-27*math.sin(heading), fill=color,
                                   width=3, arrow='last')
                canvas.create_text(x+14, y+13,
                                   text='上次确认车位' if stale else 'AMCL 当前车位',
                                   fill=color, anchor='nw')

# 在地图窗口点击：像素坐标换算为地图坐标；只记录一个参考点，供与
# AMCL 车位对照。扫描起点完全由 AMCL 提供，不参与路线。
    def on_saved_map_click(self, event):
        if self.scan_brush_mode:
            if self.auto_mode or self.map_running or self.scan_uploading:
                self.plan_preview_text.set('请先退出自动模式并停止建图，再编辑扫描范围')
                return
            if self.scan_brush_point(event) is None:
                return
            self.scan_stroke = [(event.x, event.y)]
            self.scan_drawing = True
            self.scan_draft = []
            self.draw_saved_map()
            return
        self.pending_navigation = None
        self.auto_busy = False
        info = self.saved_map_info
        if not info or self.saved_image is None:
            return
        width, height = info['display_size']
        left = (self.map_view.winfo_width()-width)/2
        top = (self.map_view.winfo_height()-height)/2
        px, py = event.x-left, event.y-top
        if not (0 <= px < width and 0 <= py < height):
            return
        gx = info['crop_left'] + px*self.saved_image.width/width + .5
        gy = info['full_height']-1-info['crop_top']-py*self.saved_image.height/height + .5
        ox, oy, yaw = info['origin'][:3]
        distance = info['resolution']
        point = [round(ox+(math.cos(yaw)*gx-math.sin(yaw)*gy)*distance, 3),
                 round(oy+(math.sin(yaw)*gx+math.cos(yaw)*gy)*distance, 3)]
        # 扫描起点由 AMCL 自动确定；这里只记下参考点，不影响路线。
        self.saved_plan_start, self.saved_plan_goal = point, None
        self.saved_plan_path = []
        self.route_points = []
        self.initial_pose_sent = False
        self.plan_preview_text.set('可点「校准 AMCL」输入车头朝向，并用实时雷达核对这个车位')
        self.start_point_text.set('参考点：(%.2f, %.2f) · 扫描起终点由预览确定' %
                                  (point[0], point[1]))
        self.draw_saved_map()
        self.draw_route_canvas()
        self.update_auto_buttons()

    def calibrate_amcl_from_map(self):
        if not self.connected or self.auto_mode or self.auto_busy or self.map_running:
            self.plan_preview_text.set('请先连接小车，退出自动模式并停止建图')
            return
        if self.saved_plan_start is None:
            self.plan_preview_text.set('请先点击小车在这张地图上的实际位置')
            return
        if self.saved_map_info['name'] != self.map_choice.get():
            self.plan_preview_text.set('请选择该地图后重新打开，再校准 AMCL')
            return
        angle = simpledialog.askfloat(
            '校准 AMCL', '输入实际车头朝向（地图向右 0°，向上 90°）',
            parent=self.map_window, minvalue=-360, maxvalue=360)
        if angle is not None:
            map_angle = self.saved_map_info['origin'][2]
            self.auto_action('preview', [*self.saved_plan_start,
                                         math.radians(angle)+map_angle])
            self.plan_preview_text.set('已提交起点提示，正在停车校准；请查看主窗口结果')

    def scan_brush_point(self, event):
        """Convert a point in the saved-map canvas to map/world coordinates."""
        info = self.saved_map_info
        if not info or self.saved_image is None:
            return None
        width, height = info['display_size']
        left = (self.map_view.winfo_width() - width) / 2
        top = (self.map_view.winfo_height() - height) / 2
        px, py = event.x - left, event.y - top
        if not (0 <= px < width and 0 <= py < height):
            return None
        gx = info['crop_left'] + px * self.saved_image.width / width + .5
        gy = info['full_height'] - 1 - info['crop_top'] - \
             py * self.saved_image.height / height + .5
        ox, oy, yaw = info['origin'][:3]
        resolution = info['resolution']
        return [round(ox + (math.cos(yaw) * gx - math.sin(yaw) * gy) * resolution, 4),
                round(oy + (math.sin(yaw) * gx + math.cos(yaw) * gy) * resolution, 4)]

    def update_scan_brush_buttons(self):
        if not hasattr(self, 'brush_button') or self.map_window is None or \
                not self.map_window.winfo_exists():
            return
        editable = not self.auto_mode and not self.map_running and not self.scan_uploading
        self.brush_button.configure(state='normal' if editable else 'disabled',
            text='退出画笔模式' if self.scan_brush_mode else '画笔圈选扫描范围')
        self.brush_clear_button.configure(state='normal' if editable and self.scan_draft
                                          else 'disabled')
        self.brush_save_button.configure(state='normal' if editable and self.connected and
                                         len(self.scan_draft) >= 3 else 'disabled')

    def toggle_scan_brush(self):
        if self.auto_mode or self.map_running or self.scan_uploading:
            self.plan_preview_text.set('请先退出自动模式并停止建图，再编辑扫描范围')
            return
        self.scan_brush_mode = not self.scan_brush_mode
        self.scan_drawing = False
        self.scan_stroke = []
        self.plan_preview_text.set('按住左键沿区域外缘画一圈，松开自动闭合；可反复重画'
                                   if self.scan_brush_mode else
                                   '画笔已关闭；可保存本次边界或查看地图')
        self.update_scan_brush_buttons()
        self.draw_saved_map()

    def on_scan_brush_drag(self, event):
        if not self.scan_brush_mode or not self.scan_drawing:
            return
        if self.scan_brush_point(event) is None:
            return
        point = (event.x, event.y)
        if math.hypot(point[0] - self.scan_stroke[-1][0],
                      point[1] - self.scan_stroke[-1][1]) >= 3:
            self.scan_stroke.append(point)
            self.draw_saved_map()

    def on_scan_brush_release(self, event):
        if not self.scan_drawing:
            return
        self.scan_drawing = False
        if self.scan_brush_point(event) is not None:
            self.scan_stroke.append((event.x, event.y))
        stroke = self.scan_stroke
        self.scan_stroke = []
        for tolerance in (3, 5, 8, 12):
            outline = simplify_stroke(stroke, tolerance)
            if len(outline) <= 300:
                break
        points = []
        for x, y in outline:
            point = self.scan_brush_point(type('Point', (), {'x': x, 'y': y})())
            if point is not None and (not points or point != points[-1]):
                points.append(point)
        try:
            area = validate_polygon(points)
        except ValueError as exc:
            self.scan_draft = []
            self.plan_preview_text.set(str(exc))
        else:
            self.scan_draft = points
            self.plan_preview_text.set('红色填充为待保存范围（约 %.2f 平方米）；确认后点“保存扫描范围到小车”' % area)
        self.draw_saved_map()
        self.update_scan_brush_buttons()

    def clear_scan_draft(self):
        self.scan_draft = []
        self.scan_stroke = []
        self.scan_drawing = False
        self.plan_preview_text.set('已撤销本次绘制；保存过的扫描范围仍在地图上')
        self.draw_saved_map()
        self.update_scan_brush_buttons()

    def save_scan_region(self):
        if self.auto_mode or self.map_running or self.scan_uploading:
            self.plan_preview_text.set('请先退出自动模式并停止建图，再保存扫描范围')
            return
        if not self.connected or not self.saved_map_info:
            self.plan_preview_text.set('请先连接小车并打开要编辑的地图')
            return
        try:
            validate_polygon(self.scan_draft)
        except ValueError as exc:
            self.plan_preview_text.set(str(exc))
            return
        name = self.saved_map_info['name']
        polygon = [list(p) for p in self.scan_draft]
        self.scan_uploading = True
        self.plan_preview_text.set('正在保存扫描范围到小车…')
        self.update_scan_brush_buttons()
        threading.Thread(target=self.upload_scan_region,
                         args=(name, polygon, self.host.get(), self.generation),
                         daemon=True).start()

    def upload_scan_region(self, name, polygon, host, generation):
        folder = self.region_dir
        destination = os.path.join(folder, name + '_scan_region.json')
        temporary = None
        try:
            os.makedirs(folder, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                    suffix='.json', prefix=name + '_region_', dir=folder,
                    delete=False) as target:
                json.dump({'map_name': name, 'polygon': polygon}, target,
                          ensure_ascii=False, indent=2)
                temporary = target.name
            if not self.local:
                self.upload_remote_region(name, host, temporary)
            os.replace(temporary, destination)
            temporary = None
            self.queue_event(generation, {'type': 'scan_region_saved',
                                          'name': name, 'polygon': polygon})
        except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            self.queue_event(generation, {'type': 'scan_region_failed',
                                          'message': str(exc)[:120]})
        finally:
            if temporary and os.path.exists(temporary):
                os.remove(temporary)

    def upload_remote_region(self, name, host, temporary):
        key = os.path.join(os.environ.get('USERPROFILE', ''), '.ssh',
                           ROBOT_SSH_KEY)
        flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        options = ['-i', key, '-o', 'BatchMode=yes',
                   '-o', 'ConnectTimeout=15', '-o', 'StrictHostKeyChecking=yes']
        if self.host_key_alias:
            options += ['-o', 'HostKeyAlias=' + self.host_key_alias]
        source_address = local_wifi_address()
        if source_address:
            options += ['-o', 'BindAddress=' + source_address]
        remote = '/home/' + ROBOT_USER + '/car_patrol/config/' + name + '_scan_region.json'
        staged = remote + '.upload'
        subprocess.run(['scp', '-q'] + options + [temporary,
            ROBOT_USER + '@' + host + ':' + staged], check=True, timeout=30,
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
            creationflags=flags)
        subprocess.run(['ssh', '-4', '-T'] + options + [ROBOT_USER + '@' + host,
            'mv ' + staged + ' ' + remote], check=True, timeout=25,
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
            creationflags=flags)

# 「规划静态 A* 路线」按钮：发 plan_preview 请求（仅预览，不行驶），
# 结果回来后由 pump 的 plan_preview 分支处理。
    def request_plan_preview(self):
        self.pending_navigation = None
        self.auto_busy = False
        if not self.connected or self.process is None:
            self.plan_preview_text.set('请先连接小车')
            return
        if self.saved_plan_start is None or self.saved_plan_goal is None:
            self.plan_preview_text.set('请先在地图上选择起点和终点')
            return
        request = dict(type='plan_preview', name=self.saved_map_info['name'],
                       start=self.saved_plan_start, goal=self.saved_plan_goal)
        if self.send_messages([request]):
            self.plan_preview_text.set('正在使用巡航包的 A* 计算路线…')
        else:
            self.plan_preview_text.set('连接已断开')

# 关闭地图窗口回调。
    def close_map_window(self):
        self.map_window.destroy()
        self.map_window = None
        self.map_image = None

# 发送手动遥控速度：自动模式下直接返回（WASD 不再控制底盘）；
# 打包 {type:'cmd', linear, angular} 写入 SSH 管道。
    def send(self, linear, angular):
        if not self.auto_mode and self.ssh_output is not None:
            self.ssh_output.submit([dict(type='cmd', linear=linear, angular=angular)],
                                   periodic=True)

    def start_camera(self):
        self.request_camera('start')

    def stop_camera(self):
        if not self.auto_mode:
            self.request_camera('stop')

    def request_camera(self, action):
        process = self.process
        if not self.connected or process is None or process.poll() is not None:
            self.camera_text.set('请先连接小车')
            return
        if self.camera_request or self.auto_busy:
            return
        if self.send_messages([{'type': 'camera_' + action}]):
            self.camera_request = action
            self.camera_text.set('摄像头：正在关闭…' if action == 'stop' else
                                 '摄像头：启动中…')
            self.update_camera_buttons()
        else:
            self.camera_text.set('摄像头：连接已断开')

# 100ms 周期任务 command_tick：
# 每秒刷新定位/停车原因/画布/按钮；
# 自动模式下只发心跳(heartbeat)，由板端看门狗维持运动许可；
# 手动模式下把 pressed+mouse_key 换算成速度发给板端，并更新运动状态文字。
    def command_tick(self):
        now = time.monotonic()
        if self.ssh_output is not None:
            reason = self.ssh_output.error(now, self.connected)
            if reason:
                self.bridge_closed(reason)
        if self.map_view_pending and now-self.map_view_pending[1] > 10.:
            self.map_view_pending = None
            self.start_point_text.set('等待地图回传超时，请重试')
        if (self.route_obstacle_points and self.route_obstacles_at is not None and
                now - self.route_obstacles_at > 1.2):
            self.route_obstacle_points = []
            self.draw_route_canvas()
            self.draw_saved_map()
        if self.offline_pending and now - self.offline_requested_at > 150.:
            self.cancel_offline_request()
            if self.auto_mode:
                self.send_messages([dict(type='coverage_cmd', cmd='pause')])
            self.auto_text.set('离线扫描准备超时，小车保持停车')
        if self.preview_pending and self.preview_pending.startswith('restore_'):
            if now - self.checkpoint_requested_at > 90.0:
                self.preview_pending = None
                self.auto_text.set('核对上次进度超时，请检查地图和 AMCL 定位后重试')
            else:
                self.advance_preview('amcl_ready')
        # auto_busy 超时兜底：若板端迟迟不回 auto_status，锁定状态会在
        # 15 秒后自动解除，避免「退出/启动」按钮永久变灰退不出自动模式。
        if self.auto_busy and self.auto_busy_since and \
                now-self.auto_busy_since > 15.0:
            self.auto_busy = False
            self.auto_busy_since = 0.0
            self.auto_text.set('操作超时：已解除按钮锁定；如仍在自动模式请再点一次退出')
            self.update_auto_buttons()
        if now-self.last_loc_render >= 1.0:
            self.last_loc_render = now
            self.refresh_localization()
            self.refresh_stop_reason()
            if self.saved_map_info is not None:
                self.draw_saved_map()
                self.draw_route_canvas()
            self.update_auto_buttons()
        if self.auto_mode:
            if self.connected and self.ssh_output is not None:
                self.ssh_output.submit([{'type': 'heartbeat'}], periodic=True)
            moving = any(abs(float(v)) > .001 for v in self.auto_output)
            self.motion_text.set('自动运动中' if moving else '已停车')
            self.motion_label.configure(fg=MAP_BLUE if moving
                                        else ACCENT)
            self.root.after(100, self.command_tick)
            return
        keys = set(self.pressed)
        if self.mouse_key:
            keys.add(self.mouse_key)
        linear, angular = (desired_velocity(keys, self.linear_speed.get(), self.turn_speed.get(),
                                            self.reverse_speed.get())
                           if self.connected and self.control_ready else (0.0, 0.0))
        self.send(linear, angular)
        if linear or angular:
            self.motion_text.set('运动中  %.2f m/s  %.2f rad/s' % (linear, angular))
            self.motion_label.configure(fg=MAP_BLUE)
        else:
            self.motion_text.set('已停车')
            self.motion_label.configure(fg=ACCENT)
        self.root.after(100, self.command_tick)

# 键盘按下：R 触发急停；自动模式或非本窗口/IP 输入框内不处理；
# 其余 w/a/s/d 取消可能存在的松键延迟任务后加入 pressed。
    def on_key_press(self, event):
        key = event.keysym.lower()
        if key == 'r':
            self.emergency_stop()
        elif self.auto_mode:
            return
        elif event.widget.winfo_toplevel() != self.root:
            return
        elif self.root.focus_get() == self.host_entry:
            # 焦点在地址栏时按键会被输入框吃掉；给出明确提示，别让用户以为坏了。
            if key in KEYS:
                self.keyboard_text.set('键盘还在地址栏：先按 Enter 或点「连接小车」')
            return
        elif key in KEYS and self.connected and self.control_ready:
            job = self.release_jobs.pop(key, None)
            if job is not None:
                self.root.after_cancel(job)
            self.pressed.add(key)

# 键盘释放：不立即移除，而是延迟 60ms（防抖/防漏帧）再 finish_release。
    def on_key_release(self, event):
        key = event.keysym.lower()
        if key in KEYS:
            job = self.release_jobs.pop(key, None)
            if job is not None:
                self.root.after_cancel(job)
            self.release_jobs[key] = self.root.after(60, lambda k=key: self.finish_release(k))

    def release_local_keys(self):
        if self.auto_mode or not (self.pressed or self.mouse_key):
            return
        focus = self.root.focus_get()
        if focus is None or focus.winfo_toplevel() != self.root:
            self.clear_drive_input()
            self.send(0.0, 0.0)

# 延迟松键真正执行：从 pressed 移除；若已无按键且无鼠标键，立即发零速。
    def finish_release(self, key):
        self.release_jobs.pop(key, None)
        self.pressed.discard(key)
        if not self.pressed and not self.mouse_key:
            self.send(0.0, 0.0)

# 窗口失焦不再自动急停（见上方绑定说明）。
# 保留键盘 R 与「暂停」按钮这两个明确的人工停车入口。

# 鼠标按下方向按钮：非自动模式下记录 mouse_key。
    def mouse_press(self, key):
        if self.connected and self.control_ready and not self.auto_mode:
            self.mouse_key = key

# 鼠标释放方向按钮：清除 mouse_key 并发零速。
    def mouse_release(self):
        self.mouse_key = None
        self.send(0.0, 0.0)

# 速度滑块变化：只更新提示文字，不再顺带急停（改的是手动速度档位）。
    def on_speed_changed(self, _value):
        if not self.slider_ready:
            return
        linear = self.linear_speed.get()
        reverse = self.reverse_speed.get()
        turn = self.turn_speed.get()
        self.speed_text.set('前进 %.2f m/s · 后退 %.2f m/s · 转向 %.2f rad/s' %
                            (linear, reverse, turn))

# 人工急停（键盘 R / 「暂停」按钮 / 断开连接时使用）：清空按键、发零速度。
# 自动模式下同时暂停覆盖任务，保证界面状态和板端一致，不会出现
# "任务停了但进度页还在跑"的假象。没有任何界面动作会隐式调用它。
    def emergency_stop(self):
        self.cancel_offline_request()
        if self.preview_pending and self.preview_pending.startswith('restore_'):
            self.preview_pending = None
        self.pending_navigation = None
        self.auto_busy = False
        self.clear_drive_input()
        if self.ssh_output is not None:
            self.ssh_output.submit(self.stop_messages(), urgent=True)
        if self.auto_mode:
            self.auto_motion_mode = 'STOP'
        self.motion_text.set('已停车')

    def clear_drive_input(self):
        self.pressed.clear()
        self.mouse_key = None
        for job in self.release_jobs.values():
            self.root.after_cancel(job)
        self.release_jobs.clear()

    def stop_messages(self):
        if self.auto_mode:
            return [{'type': 'point_pause'}, {'type': 'coverage_cmd', 'cmd': 'pause'}]
        return [dict(type='cmd', linear=0., angular=0.)]

# 主动断开：先急停，关闭 SSH 管道，递增 generation 使旧消息失效，
# 复位界面状态并切回雷达视图。
    def disconnect(self, offline=False):
        self.cancel_reconnect()
        output = self.ssh_output
        self.ssh_output = None
        if output is not None:
            output.close(final_messages=() if offline else self.stop_messages())
        self.cancel_offline_request()
        self.clear_drive_input()
        self.pending_navigation = None
        self.map_view_pending = None
        self.pending_inline_map_name = None
        self.pending_map_save = False
        self.preview_pending = None
        self.auto_mode = False
        self.scan_reconnect_pending = False
        self.auto_busy = False
        self.home_locked = False
        self.amcl_pose = None
        self.amcl_received_at = 0.
        self.clear_checked_map_pose()
        self.process = None
        self.connected = False
        self.connecting = False
        self.control_ready = False
        self.generation += 1
        self.connect_button.configure(state='normal')
        self.status_text.set('离线扫描已交给小车' if offline else '已断开')
        self.detail_text.set('小车将自行扫描并在回到终点后蜂鸣' if offline
                             else '已请求停车并关闭控制连接')
        self.motion_text.set('已停车')
        if offline:
            self.motion_text.set('离线执行')
        self.map_running = False
        self.map_text.set('地图：连接已断开')
        self.clear_camera_view()
        self.update_map_buttons()
        self.set_view('radar')

# 关闭窗口：先断开停车，再销毁窗口。
    def on_close(self):
        self.disconnect()
        self.root.destroy()


# 程序入口：创建 Tk 根窗口、构建 Dashboard、进入主事件循环。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--local', action='store_true',
                        help='run directly against the robot on this computer')
    args = parser.parse_args()
    if sys.platform == 'win32':
        # Tcl msgcat uses this locale before trying its optional registry DLL.
        os.environ.setdefault('LC_MESSAGES', 'zh_CN')
    root = tk.Tk()
    Dashboard(root, local=args.local)
    root.mainloop()


if __name__ == '__main__':
    main()
