"""Live ROS visualization of the recorded Lab6 office flight and hybrid estimates."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import traceback

import numpy as np
from PIL import Image, ImageTk
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = Path('/root/autodl-tmp/vnav2023')
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--rate', type=float, default=1.0)
parser.add_argument('--limit', type=int, default=0)
args = parser.parse_args()
assert args.rate > 0 and args.limit >= 0
stop_requested = False

def request_stop(signum=None, frame=None):
    global stop_requested
    stop_requested = True

signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)

window = tk.Tk()
window.title('VNAV Lab6 - Office Flight and Live Relative Pose Estimation')
window.geometry('1240x750')
window.configure(background='#edf2f8')
window.bind('<Escape>', lambda event: request_stop())
window.protocol('WM_DELETE_WINDOW', request_stop)

def callback_error(kind, value, tb):
    traceback.print_exception(kind, value, tb)
    request_stop()
    window.quit()

window.report_callback_exception = callback_error
tk.Label(window, text='LAB 6  |  VISUAL MOTION ESTIMATION', font=('DejaVu Sans', 17, 'bold'),
         background='#edf2f8', foreground='#17324f').pack(anchor='w', padx=18, pady=(12, 2))
headline = tk.StringVar(value='Starting ROS frontend and hybrid solver workers...')
tk.Label(window, textvariable=headline, background='#edf2f8', anchor='w', font=('DejaVu Sans', 10)).pack(fill='x', padx=18)
panels = tk.Frame(window, background='#edf2f8')
panels.pack(fill='both', expand=True, padx=14, pady=10)
left = tk.Frame(panels, background='white')
left.pack(side='left', fill='both', expand=True, padx=4)
right = tk.Frame(panels, background='white')
right.pack(side='right', fill='both', expand=True, padx=4)
tk.Label(left, text='Camera and SIFT correspondences', background='white', font=('DejaVu Sans', 12, 'bold')).pack(pady=8)
camera = tk.Label(left, background='#16202b')
camera.pack(fill='both', expand=True)
tk.Label(right, text='Recorded body motion and GT-assisted pose view', background='white', font=('DejaVu Sans', 11, 'bold')).pack(pady=8)
scene = tk.Canvas(right, width=500, height=440, background='#f6f9fd', highlightthickness=0)
scene.pack(fill='both', expand=True)
cards = tk.Frame(window, background='#edf2f8')
cards.pack(fill='x', padx=18)
values = []
for label in ['Rotation RPE (deg)', 'Translation direction L2', 'GT-assisted position delta (m)', 'Altitude / speed (m, m/s)']:
    item = tk.Frame(cards, background='white', padx=8, pady=6)
    item.pack(side='left', fill='x', expand=True, padx=3)
    tk.Label(item, text=label, background='white', font=('DejaVu Sans', 8)).pack()
    value = tk.StringVar(value='--')
    tk.Label(item, textvariable=value, background='white', foreground='#174875', font=('DejaVu Sans', 15, 'bold')).pack()
    values.append(value)
controls = tk.Frame(window, background='#edf2f8')
controls.pack(fill='x', padx=20, pady=10)
note = 'Pose display uses previous GT and GT translation scale.  Space pauses playback.  Esc exits.'
tk.Label(window, text=note, background='#edf2f8', foreground='#52657a', font=('DejaVu Sans', 9)).pack(pady=(0, 8))

log_dir = Path(tempfile.mkdtemp(prefix='gui019-', dir=ROOT/'lab6/results'))
log = (log_dir/'run.log').open('w')
command = [sys.executable, '-u', str(HERE/'run_fast.py'), '--demo', '--limit', str(args.limit),
           '--rate', str(args.rate), '--label', 'visual', '--workers', '4', '--window', '8']
process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                           stdin=subprocess.DEVNULL, start_new_session=True)
print('GUI_LOG', log_dir, flush=True)
output = None
ready = False
paused = False
subscribers = []
lock = threading.Lock()
ground_truth = {}
estimates = {}
relatives = {}
images = {}
statuses = {}
previous_stamp = {}
last_gt = None
last_display = None
displayed = []
last_errors = None
route = None
transform = np.array([[.866, -.5, 0], [.25, .433, -.866]])
projection_scale = 1.0
projection_offset = np.zeros(2)
TBC = None
TCB = None

def pose_matrix(pose):
    q = pose.orientation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return matrix

def receive_gt(message):
    global last_gt
    ns = message.header.stamp.to_nsec()
    body = pose_matrix(message.pose.pose)
    velocity = message.twist.twist.linear
    speed = np.linalg.norm([velocity.x, velocity.y, velocity.z])
    with lock:
        previous_stamp[ns] = last_gt
        ground_truth[ns] = (body, body @ TBC, speed)
        last_gt = ns

def receive_estimate(message):
    matrix = pose_matrix(message.pose)
    with lock:
        estimates[message.header.stamp.to_nsec()] = matrix @ TCB

def receive_relative(message):
    matrix = pose_matrix(message.pose)
    with lock:
        relatives[message.header.stamp.to_nsec()] = matrix

def receive_image(message):
    with lock:
        images[message.header.stamp.to_nsec()] = message
        while len(images)>80:
            images.pop(next(iter(images)))

def receive_status(message):
    item = json.loads(message.data)
    with lock:
        statuses[item['stamp_ns']] = item

def project(points):
    return np.asarray(points) @ transform.T * projection_scale + projection_offset

def reset_scene():
    global projection_scale, projection_offset
    if route is None:
        return
    scene.update_idletasks()
    width, height = scene.winfo_width(), scene.winfo_height()
    if width<100 or height<100:
        return
    projected = route @ transform.T
    low, high = projected.min(axis=0), projected.max(axis=0)
    extent = np.maximum(high-low, 1)
    projection_scale = min((width-70)/extent[0], (height-100)/extent[1])
    projection_offset = np.array([width/2, height/2])-(low+high)/2*projection_scale
    scene.delete('all')
    coordinates = project(route).reshape(-1).tolist()
    scene.create_line(*coordinates, fill='#d7e1ed', width=2)
    scene.create_text(14, 16, text='Blue  Ground truth', anchor='w', fill='#2775ba', font=('DejaVu Sans', 9))
    scene.create_text(14, 35, text='Orange  GT-assisted estimate', anchor='w', fill='#d77620', font=('DejaVu Sans', 9))
    for axis, color, label in zip(np.eye(3), ['#ce4d4d', '#329773', '#4d72bf'], 'XYZ'):
        direction = transform @ axis * 30
        origin = np.array([45, height-45])
        end = origin+direction
        scene.create_line(*origin, *end, fill=color, arrow='last', width=2)
        scene.create_text(*(end+np.array([0, -7])), text=label, fill=color, font=('DejaVu Sans', 9))

def toggle_view():
    global transform, last_display
    if transform[1, 2] == 0:
        transform = np.array([[.866, -.5, 0], [.25, .433, -.866]])
    else:
        transform = np.array([[1., 0, 0], [0, -1., 0]])
    reset_scene()
    last_display = None

def scene_resized(event):
    global last_display
    reset_scene()
    last_display = None

scene.bind('<Configure>', scene_resized)

def toggle_pause(event=None):
    global paused
    if not ready:
        return
    paused = not paused
    marker = output/'GUI_PAUSE'
    if paused:
        marker.touch()
    else:
        marker.unlink(missing_ok=True)
    pause_button.configure(text='Resume' if paused else 'Pause')

pause_button = tk.Button(controls, text='Pause', command=toggle_pause, state='disabled', width=12)
pause_button.pack(side='left', padx=4)
tk.Button(controls, text='3D / top view', command=toggle_view, width=15).pack(side='left', padx=4)
tk.Button(controls, text='Exit', command=request_stop, width=10).pack(side='right', padx=4)
window.bind('<space>', toggle_pause)

def draw_drone(body, color):
    center = project(body[:3, 3])
    for axis in [0, 1]:
        direction = transform @ body[:3, axis]
        direction = direction/max(np.linalg.norm(direction), .1)*11
        scene.create_line(*(center-direction), *(center+direction), fill=color, width=3, tags='motion')
        for rotor in [center-direction, center+direction]:
            scene.create_oval(rotor[0]-3, rotor[1]-3, rotor[0]+3, rotor[1]+3,
                              fill=color, outline='white', tags='motion')
    scene.create_oval(center[0]-3, center[1]-3, center[0]+3, center[1]+3, fill=color, outline=color, tags='motion')

def initialize_ros():
    global ready, TBC, TCB, route
    import rospy
    from sensor_msgs.msg import Image as RosImage
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    context = json.loads((output/'DEMO_CONTEXT.json').read_text())
    os.environ.update(ROS_MASTER_URI=context['ROS_MASTER_URI'], ROS_HOSTNAME='127.0.0.1')
    os.environ.pop('ROS_IP', None)
    TBC = np.array(context['TBC']);TCB = np.linalg.inv(TBC);route = np.array(context['route'])
    rospy.init_node('lab6_visual_demo', anonymous=True, disable_signals=True)
    subscribers.extend([
        rospy.Subscriber('/shared_frontend/demo_image', RosImage, receive_image, queue_size=1, buff_size=24*1024**2, tcp_nodelay=True),
        rospy.Subscriber('/office_input/ground_truth', Odometry, receive_gt, queue_size=128, tcp_nodelay=True),
        rospy.Subscriber('/lab6_fast/estimated_pose', PoseStamped, receive_estimate, queue_size=128, tcp_nodelay=True),
        rospy.Subscriber('/lab6_fast/relative_pose', PoseStamped, receive_relative, queue_size=128, tcp_nodelay=True),
        rospy.Subscriber('/lab6_fast/status', String, receive_status, queue_size=128, tcp_nodelay=True)])
    reset_scene()
    ready = True

def refresh():
    global output, last_display, last_errors
    if stop_requested:
        window.quit()
        return
    if output is None:
        text = (log_dir/'run.log').read_text(errors='replace')
        line = next((line for line in text.splitlines() if line.startswith('OUTPUT ')), None)
        if line:
            output = Path(line.split('OUTPUT ', 1)[1])
            print('OUTPUT', output, flush=True)
    if output is not None and not ready and (output/'DEMO_READY').exists():
        initialize_ros()
    if ready and not (output/'GUI_READY').exists() and all(s.get_num_connections()>0 for s in subscribers):
        (output/'GUI_READY').touch()
        pause_button.configure(state='normal')
        window.update_idletasks()
        geometry=dict(x=window.winfo_rootx(),y=window.winfo_rooty(),width=window.winfo_width(),height=window.winfo_height())
        (log_dir/'WINDOW.json').write_text(json.dumps(geometry)+'\n')
        print('GUI_READY', flush=True)
    if ready:
        with lock:
            common = images.keys() & estimates.keys() & relatives.keys() & ground_truth.keys()
            ns = max(common) if common else None
            if ns is not None and ns != last_display:
                message = images[ns]
                actual_body, actual_camera, speed = ground_truth[ns]
                estimated_body = estimates[ns]
                relative = relatives[ns]
                prev = previous_stamp.get(ns)
                previous_camera = ground_truth[prev][1] if prev in ground_truth else None
                state = statuses.get(ns, {})
                gt_points = [value[0][:3, 3] for stamp, value in ground_truth.items() if stamp<=ns]
                estimate_points = [value[:3, 3] for stamp, value in estimates.items() if stamp<=ns]
                frame_count = len(estimates)
            else:
                message = None
        if message is not None:
            image = Image.frombytes('RGB', (message.width, message.height), message.data, 'raw', 'BGR', message.step)
            image.thumbnail((660, 440), Image.Resampling.BILINEAR)
            photo = ImageTk.PhotoImage(image)
            camera.configure(image=photo, width=660, height=440)
            camera.image = photo
            scene.delete('motion')
            for points, color in [(gt_points, '#2775ba'), (estimate_points, '#d77620')]:
                if len(points)>1:
                    step = max(1,len(points)//800)
                    scene.create_line(*project(points[::step]).reshape(-1).tolist(), fill=color, width=2, tags='motion')
            draw_drone(actual_body, '#2775ba')
            draw_drone(estimated_body, '#d77620')
            position_error = np.linalg.norm(actual_body[:3, 3]-estimated_body[:3, 3])
            angle = None;direction = None
            if previous_camera is not None:
                truth = np.linalg.inv(previous_camera) @ actual_camera
                angle = np.degrees(np.arccos(np.clip((np.trace(truth[:3,:3].T @ relative[:3,:3])-1)/2, -1, 1)))
                baseline = np.linalg.norm(truth[:3,3])
                if baseline>1e-6:
                    direction = np.linalg.norm(truth[:3,3]/baseline-relative[:3,3]/np.linalg.norm(relative[:3,3]))
            values[0].set(f'{angle:.3f}' if angle is not None else '--')
            values[1].set(f'{direction:.4f}' if direction is not None else 'low baseline')
            values[2].set(f'{position_error:.4f}')
            values[3].set(f'{actual_body[2,3]:.2f} / {speed:.2f}')
            last_display = ns
            displayed.append((ns, time.monotonic()))
            recent = displayed[-30:]
            fps = (len(recent)-1)/(recent[-1][1]-recent[0][1]) if len(recent)>1 else 0
            elapsed = (ns-next(iter(ground_truth)))*1e-9
            headline.set(f'Office flight | Hybrid estimate | {args.rate:g}x target | pair {frame_count} | data {elapsed:.1f}s | display {fps:.1f} fps | queue {state.get("queue_seconds",0):.2f}s')
            last_errors = dict(stamp_ns=ns,rotation_deg=angle,translation_direction_l2=direction,body_position_delta=position_error)
        if process.poll() is not None:
            headline.set(f'Playback finished, exit code {process.returncode}.  You may inspect the final view or press Esc.')
            pause_button.configure(state='disabled')
        elif paused:
            headline.set('Paused.  Press Space or Resume to continue.')
    elif process.poll() is not None:
        headline.set(f'Startup ended, exit code {process.returncode}. See {log_dir / "run.log"}')
    window.after(33, refresh)

window.after(0, refresh)
try:
    window.mainloop()
finally:
    window.destroy()
    if ready:
        for subscriber in subscribers:
            subscriber.unregister()
        import rospy
        rospy.signal_shutdown('Viewer closed')
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=35)
        except subprocess.TimeoutExpired:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill();process.wait()
    log.close()
    summary = dict(output=str(output) if output else None,displayed_frames=len(displayed),last_errors=last_errors,
                   child_exit_code=process.returncode,stopped_by_user=stop_requested)
    if len(displayed)>1:
        summary['display_fps']=(len(displayed)-1)/(displayed[-1][1]-displayed[0][1])
    (log_dir/'GUI_SUMMARY.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2),flush=True)
