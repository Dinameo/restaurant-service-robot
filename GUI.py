from Obstacles import Obstacles
import matplotlib.pyplot as plt
import numpy as np
from Robot import Robot
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import tkinter as tk
from tkinter import ttk
from Lidar import Lidar
from DWA_planner import DWA_Planner
from Person import Person
from collections import deque

import random
MIN_DIST_TO_GOAL = 0.5
class FakEvent:
    def __init__(self, key=None, x=None, y=None, inaxes=None):
        self.key = key
        self.xdata = x
        self.ydata = y
        self.inaxes = inaxes
class GUI:
    def __init__(self):
        self.root = tk.Tk()
        self._closed = False
        self.num_persons = 3
        self.persons = []
        self.root.title("Robot Simulation")
        self.fig, self.ax = plt.subplots(figsize=(9, 9))
        self.ax.set_title("Robot Simulation")
        self.ax.set_xlim(-20, 20)
        self.ax.set_ylim(-20, 20)
        self.ax.set_aspect('equal')
        self.ax.grid(True, alpha=0.3)
        

        
        self.ser_robot1 = None
        self.ser_robot2 = None
        
        self.auto = False
        
        
        # Đăng ký sự kiện đóng cửa sổ
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
            
        
        self.planning_mode1 = 'dwa'
        self.planning_mode2 = 'dwa'
        
        self.goal_marker1, = self.ax.plot([], [], 'gx', markersize=12, label="Goal Robot 1")
        self.goal_marker2, = self.ax.plot([], [], 'mx', markersize=12, label="Goal Robot 2")
        
        self.obstacles = Obstacles()
        self.path_line, = self.ax.plot([], [], 'g--', linewidth=1.5, label='Robot 1 Path', zorder=2, alpha=0.1)
        
        # Robot 1
        self.robot1 = Robot(
            robot_length=1.5, 
            robot_width=0.8,
            wheel_length=0.8, 
            wheel_width=0.4, 
            L=1.2, 
            dt=0.1,
            color='green')
        
        # Robot 2
        self.robot2 = Robot(
            robot_length=1.5, 
            robot_width=0.8,
            wheel_length=0.8, 
            wheel_width=0.4, 
            L=1.2, 
            dt=0.1,
            color='purple')
        self.robot2.set_position(-14, -5)
        self.path_line2, = self.ax.plot([], [], 'm--', linewidth=1.5, label='Robot 2 Path', zorder=2, alpha=0.1)
        
        self.robot1.task = 'idle'   # idle | serving | return_home
        self.robot2.task = 'idle'
        self.lidar = Lidar(num_points=90, max_dis=10.0, noise_std=0.05)
        self.lidar2 = Lidar(num_points=90, max_dis=10.0, noise_std=0.05)
        self.lidar_scan_points = self.ax.scatter([], [], s=5, c='red', alpha=0.1)
        self.lidar_scan_points2 = self.ax.scatter([], [], s=5, c='red', alpha=0.1)

        # DWA planners (local)
        self.dwa = DWA_Planner(
            robot=self.robot1,
            obstacles=self.obstacles,
            lidar=self.lidar,
            dt=0.1,
            predict_time=1.0
        )
        self.dwa2 = DWA_Planner(
            robot=self.robot2,
            obstacles=self.obstacles,
            lidar=self.lidar2,
            dt=0.1,
            predict_time=1.0
        )

        # --- Add static obstacles here ---
        self.obstacles.add_rectangle(-5, 10, 3, 3, color='green')
        self.obstacles.add_rectangle(5, 10, 3, 3, color='green')
        self.obstacles.add_rectangle(-5, 0, 3, 3, color='green')
        self.obstacles.add_rectangle(5, 0, 3, 3, color='green')
        self.obstacles.add_rectangle(-5, -10, 3, 3, color='green')
        self.obstacles.add_rectangle(5, -10, 3, 3, color='green')

        self.obstacles.add_circle(0, 11.5, 1.2, color='red', label='B1', is_obs=False)
        self.obstacles.add_circle(10, 11.5, 1.2, color='red', label='B2', is_obs=False)
        self.obstacles.add_circle(0, 1.5, 1.2, color='red', label='B3', is_obs=False)
        self.obstacles.add_circle(10, 1.5, 1.2, color='red', label='B4', is_obs=False)
        self.obstacles.add_circle(0, -8.5, 1.2, color='red', label='B5', is_obs=False)
        self.obstacles.add_circle(10, -8.5, 1.2, color='red', label='B6', is_obs=False)

        
        self.obstacles.add_circle(-14, 5, 1.2, color='green', label='H1', is_obs=False)
        self.obstacles.add_circle(-14, -5, 1.2, color='purple', label='H2', is_obs=False)

        self.obstacles.add_rectangle(-18, -5, 2, 10, color='#8B4513')
        

        self.obstacles.add_rectangle(-20, -20, 40, 0.5, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(-20, 19.5, 40, 0.5, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(-20, -20, 0.5, 40, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(19.5, -20, 0.5, 40, color='black', linewidth=0.0)

        
        # --- Now initialize A* planners (Hybrid, PureAstar) after static obstacles ---
        from Hybrid_planner import HybridPlanner
        self.hybrid1 = HybridPlanner(
            robot=self.robot1,
            obstacles=self.obstacles,
            lidar=self.lidar,
            map_xlim=(-20, 20),
            map_ylim=(-20, 20),
            dt=0.1,
            grid_res=1
        )
        self.hybrid2 = HybridPlanner(
            robot=self.robot2,
            obstacles=self.obstacles,
            lidar=self.lidar2,
            map_xlim=(-20, 20),
            map_ylim=(-20, 20),
            dt=0.1,
            grid_res=1
        )

        from Pure_Astar_planner import PureAstarPlanner
        self.astar1 = PureAstarPlanner(
            robot=self.robot1,
            obstacles=self.obstacles,
            lidar=self.lidar,
            map_xlim=(-20, 20),
            map_ylim=(-20, 20),
            dt=0.1,
            grid_res=0.5
        )
        self.astar2 = PureAstarPlanner(
            robot=self.robot2,
            obstacles=self.obstacles,
            lidar=self.lidar2,
            map_xlim=(-20, 20),
            map_ylim=(-20, 20),
            dt=0.1,
            grid_res=0.6
        )
        
        self.request_queue = deque()



        self.astar_wait_counter1 = 0
        self.astar_wait_counter2 = 0

                
        self.robot1.set_position(-14, 5)
        self.robot2.set_position(-14, -5)
        self.robot1.draw(self.ax)
        self.robot2.draw(self.ax)
        self.ax.legend(loc='upper left', fontsize=8)
        
        self.robot1.parking = None
        self.robot2.parking = None
        
        # (moved to create_restaurant_layout)
        
        # A* path cho từng robot
        self.global_path1 = None
        self.current_waypoint_idx1 = 0
        self.astar_path_line1, = self.ax.plot([], [], 'g-', linewidth=2, label='A* Path 1', alpha=0.3, zorder=1)
        
        self.global_path2 = None
        self.current_waypoint_idx2 = 0
        self.astar_path_line2, = self.ax.plot([], [], 'm-', linewidth=2, label='A* Path 2', alpha=0.3, zorder=1)
        
        # Waypoints
        self.waypoints = []
        self.waypoint_markers, = self.ax.plot([], [], 'o', color='orange', markersize=8, label='Waypoints')
        self.waypoint_texts = []  # List to store text annotations
        self.waypoint_marker_objects = []  # List to store individual marker objects
        self.add_waypoint_mode = False
        self.running_sequence = False
        self.sequence_robot = None
        self.current_seq_idx = 0
        
        # Robot cuối cùng được yêu cầu
        self.last_requested_robot = None 
        self.algorithm_var1 = None
        self.algorithm_var2 = None
    def on_close(self):
        """Hàm xử lý khi đóng cửa sổ để hủy animation và callback."""
        self._closed = True
        try:
            if hasattr(self, 'ani') and self.ani:
                self.ani.event_source.stop()
        except Exception:
            pass
        self.root.destroy()
    
    def on_algorithm_change1(self, event=None):
        selected = self.algorithm_var1.get()
        # selected_robot = self.selected_goal_robot.get()

        # if selected_robot == 'robot1':
        self.planning_mode1 = {
            "DWA": "dwa",
            "A*": "astar",
            "DWA + A*": "hybrid"
        }[selected]
        print("Robot 1 mode =", self.planning_mode1)
        # else:
        # self.planning_mode2 = {
        #     "DWA": "dwa",
        #     "A*": "astar",
        #     "DWA + A*": "hybrid"
        # }[selected]
        # print("Robot 2 mode =", self.planning_mode2)
    def on_algorithm_change2(self, event=None):
        selected = self.algorithm_var2.get()
        selected_robot = self.selected_goal_robot.get()

        # if selected_robot == 'robot1':
        # self.planning_mode1 = {
        #     "DWA": "dwa",
        #     "A*": "astar",
        #     "DWA + A*": "hybrid"
        # }[selected]
        # print("Robot 1 mode =", self.planning_mode1)
        # else:
        self.planning_mode2 = {
            "DWA": "dwa",
            "A*": "astar",
            "DWA + A*": "hybrid"
        }[selected]
        print("Robot 2 mode =", self.planning_mode2)

            
    def add_person(self):
        self.num_persons += 1
        person = Person(obstacles=self.obstacles)
        self.ax.add_patch(person.arrow)
        self.persons.append(person)
        self.obstacles.obstacles.append(person.get_obs())
        self.ax.add_patch(person.get_obs()['shape'])   
        self.num_persons_label.config(
            text=f"Number of Persons: {self.num_persons}"
        ) 
    def remove_person(self):
        if self.num_persons <= 0 or not self.persons:
            return
        # Remove the last person added
        person = self.persons.pop()
        person.arrow.remove()
        self.num_persons -= 1
        # Remove the patch from the axes
        if hasattr(person, 'patch') and person.patch in self.ax.patches:
            person.patch.remove()
        # Remove the corresponding obstacle
        for obs in self.obstacles.obstacles:
            if obs['type'] == 'circle-person' and obs['shape'] is person.patch:
                self.obstacles.obstacles.remove(obs)
                break
        self.num_persons_label.config(
            text=f"Number of Persons: {self.num_persons}"
        )
        self.canvas.draw_idle()
    
    def toggle_auto_mode(self):
        self.auto = not self.auto
        print(f"Auto mode set to {self.auto}")
        text = "Auto Mode: ON"
        color = "#4CAF50"
        if not self.auto:
            text = "Auto Mode: OFF"
            color = "#f44336"
        self.auto_mode_btn.config(
            text=text,
            bg=color
        )
        if self.auto:
            self.generate_request()
        elif not self.auto:
            self.robot1.task = 'idle'
            self.robot2.task = 'idle'
            self.robot1.mode = 'control'
            self.robot2.mode = 'control'
            self.request_queue.clear()
            if self.ser_robot1 is not None:
                self.ser_robot1.set_facecolor('red')
                self.ser_robot1 = None
            if self.ser_robot2 is not None:
                self.ser_robot2.set_facecolor('red')
                self.ser_robot2 = None
            self.update_request_listbox()
            self.robot1.stop()
            self.robot2.stop()
            
            self.robot1.parking['shape'].set_facecolor('green')
            self.robot2.parking['shape'].set_facecolor('purple')
        

    
    def control(self, ctrl_event):
        if ctrl_event == 'up':
            self.on_key(FakEvent('up'))
        elif ctrl_event == 'down':
            self.on_key(FakEvent('down'))
        elif ctrl_event == 'left':
            self.on_key(FakEvent('left'))
        elif ctrl_event == 'right':
            self.on_key(FakEvent('right'))
        elif ctrl_event == 'stop':
            self.on_key(FakEvent(' '))
    def generate_request(self):
        tables = ['B1', 'B2', 'B3', 'B4', 'B5', 'B6']
        table = random.choice(tables)
        if table not in self.request_queue and table not in [self.robot1.table, self.robot2.table]:
            self.request_queue.append(table)
            print(f"Bàn {table} gửi yêu cầu phục vụ")
            # Cập nhật bảng yêu cầu phục vụ
            self.update_request_listbox()

    def scheduler(self):
        for robot, name in [
            (self.robot1, 'Robot 1'),
            (self.robot2, 'Robot 2')
        ]:
            if robot.task == 'idle' and robot.mode == 'control' and self.request_queue:
                table = self.request_queue.popleft()

                print(f"{name} nhận phục vụ {table}")
                robot.task = 'serving'
                robot.table = table
                # Cập nhật bảng yêu cầu phục vụ
                self.update_request_listbox()

                self.serve_table(
                    selection=table,
                    robot=robot,
                    robot_name=name
                )

    def on_reach_table(self, robot, robot_name):
        print(f"Robot phục vụ xong")
        robot.task = 'return_home'
        robot.mode = 'auto'
        robot.tabel = None
        self.onclick(FakEvent(inaxes='rthome'), robot=robot, robot_name=robot_name)
        robot.parking['shape'].set_facecolor('red')




            
    def create_restaurant_layout(self):
        
        main_frame = tk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # Left frame - Plot
        left_frame = tk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas = FigureCanvasTkAgg(self.fig, master=left_frame)
        self.canvas.get_tk_widget().pack(
            fill='both',
            expand=True
        )
        self.canvas.draw()
        # Now safe to connect events and animation
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.canvas.mpl_connect('button_press_event', self.onclick)
        # self.ani = FuncAnimation(self.fig, self.update, interval=100, blit=False, cache_frame_data=False)
        
        # Middle frame - Controls and Status (width=300)
        middle_frame = tk.Frame(main_frame, width=300)
        middle_frame.pack(side='left', fill='y', padx=(10, 0))
        middle_frame.pack_propagate(False)
        
        # Right frame - Waypoints (width=400)
        right_frame = tk.Frame(main_frame, width=400)
        right_frame.pack(side='right', fill='y', padx=(10, 0))
        right_frame.pack_propagate(False)
        
        # Robot Status Frame with 2 columns
        infor_frame = tk.LabelFrame(
            middle_frame, 
            text="Robot Information", 
            font=('Arial', 12, 'bold'), 
            padx=5, pady=5
        )
        infor_frame.pack(fill='x', pady=(0, 10))
        
        # Create 2 columns for 2 robots
        robot1_col = tk.Frame(infor_frame)
        robot1_col.pack(side='left', fill='both', expand=True, padx=5)
        
        robot2_col = tk.Frame(infor_frame)
        robot2_col.pack(side='right', fill='both', expand=True, padx=5)
        
        # Robot 1 status
        tk.Label(robot1_col, text="Robot 1", font=('Arial', 11, 'bold'), fg='green').pack()
        self.pos_label = tk.Label(robot1_col, text="Pos: (0.0, 0.0)", font=('Arial', 9), anchor='w')
        self.pos_label.pack(fill='x', pady=2)
        self.theta_label = tk.Label(robot1_col, text="Angle: 0.0°", anchor='w', font=('Arial', 9))
        self.theta_label.pack(fill='x', pady=2)
        self.vel_label = tk.Label(robot1_col, text="V: 0.0 m/s", anchor='w', font=('Arial', 9))
        self.vel_label.pack(fill='x', pady=2)
        self.omega_label = tk.Label(robot1_col, text="ω: 0.0 rad/s", anchor='w', font=('Arial', 9))
        self.omega_label.pack(fill='x', pady=2)
        self.obs_detect_label = tk.Label(robot1_col, text="Obs: inf m", anchor='w', font=('Arial', 9))
        self.obs_detect_label.pack(fill='x', pady=2)
        self.warrning_label = tk.Label(robot1_col, text="Safe", anchor='w', font=('Arial', 9, 'bold'), fg='green')
        self.warrning_label.pack(fill='x', pady=2)
        self.mode_label = tk.Label(robot1_col, text="Mode: control", anchor='w', font=('Arial', 9))
        self.mode_label.pack(fill='x', pady=2)
        
        
        # Robot 2 status
        tk.Label(robot2_col, text="Robot 2", font=('Arial', 11, 'bold'), fg='purple').pack()
        self.pos_label2 = tk.Label(robot2_col, text="Pos: (0.0, 0.0)", font=('Arial', 9), anchor='w')
        self.pos_label2.pack(fill='x', pady=2)
        self.theta_label2 = tk.Label(robot2_col, text="Angle: 0.0°", anchor='w', font=('Arial', 9))
        self.theta_label2.pack(fill='x', pady=2)
        self.vel_label2 = tk.Label(robot2_col, text="V: 0.0 m/s", anchor='w', font=('Arial', 9))
        self.vel_label2.pack(fill='x', pady=2)
        self.omega_label2 = tk.Label(robot2_col, text="ω: 0.0 rad/s", anchor='w', font=('Arial', 9))
        self.omega_label2.pack(fill='x', pady=2)
        self.obs_detect_label2 = tk.Label(robot2_col, text="Obs: inf m", anchor='w', font=('Arial', 9))
        self.obs_detect_label2.pack(fill='x', pady=2)
        self.warrning_label2 = tk.Label(robot2_col, text="Safe", anchor='w', font=('Arial', 9, 'bold'), fg='green')
        self.warrning_label2.pack(fill='x', pady=2)
        self.mode_label2 = tk.Label(robot2_col, text="Mode: control", anchor='w', font=('Arial', 9))
        self.mode_label2.pack(fill='x', pady=2)
        
        
        
        control_frame = tk.LabelFrame(
            middle_frame, 
            text="Controls", 
            font=('Arial', 12, 'bold'), 
            padx=10, pady=15
        )
        control_frame.pack(fill='x')

        
        btn_forward = tk.Button(
            control_frame,
            text="Forward",
            command=lambda: self.control('up'),
            width=10,
            height=2,
        )
        btn_forward.grid(row=0, column=1, pady=5)
        
        btn_left = tk.Button(
            control_frame,
            text="Left",
            command=lambda: self.control('left'),
            width=10,
            height=2,
        )
        btn_left.grid(row=1, column=0, pady=5, padx=5)       
        btn_right = tk.Button(
            control_frame,
            text="Right",
            command=lambda: self.control('right'),
            width=10,
            height=2,
            
        )
        btn_right.grid(row=1, column=2, pady=5, padx=5)
        
        btn_backward = tk.Button(
            control_frame,
            text="Backward",
            command=lambda: self.control('down'),
            width=10,
            height=2,
        )
        btn_backward.grid(row=2, column=1, pady=5)
        
        btn_stop = tk.Button(
            control_frame,
            text="Stop",
            command=lambda: self.control('stop'),
            width=10,
            height=2,
        )
        btn_stop.grid(row=1, column=1, pady=5)
        
        # Algorithm selection dropdown
        
        
        
        
        btn_reset = tk.Button(
            control_frame,
            text="Reset",
            command=self.reset_robot,
            width=10,
            height=2,
        )
        btn_reset.grid(row=4, column=1, pady=5)
        
        
        btn_rthome = tk.Button(
            control_frame,
            text="Return Home",
            command=lambda: self.onclick(FakEvent(inaxes='rthome')),
            width=10,
            height=2,
            
        )
        btn_rthome.grid(row=4, column=0, pady=5, padx=5)
        
        
        self.dynamic_obs_frame = tk.LabelFrame(
            middle_frame, 
            text="Dynamic Obstacles", 
            font=('Arial', 12, 'bold')
        )
        
        self.dynamic_obs_frame.pack(fill='x', pady=10)
        
        self.num_persons_label = tk.Label(
            self.dynamic_obs_frame,
            text=f"Number of Persons: {self.num_persons}",
            font=('Arial', 10)
        )
        self.num_persons_label.pack(fill='x', pady=5)
        
        add_person_button = tk.Button(
            self.dynamic_obs_frame,
            command=self.add_person,
            text="+",
            font=('Arial', 12, 'bold'),
            width=8,
        )
        add_person_button.pack(side='left', padx=15, pady=5)
        self.remove_person_button = tk.Button(
            self.dynamic_obs_frame,
            command=self.remove_person,
            text="-",
            font=('Arial', 12, 'bold'),
            width=8,
        )
        self.remove_person_button.pack(side='right', padx=15, pady=5)
        
        self.table_frame = tk.LabelFrame(
            middle_frame, 
            text="Danh sách bàn", 
            font=('Arial', 12, 'bold'),            
        )
        self.table_frame.pack(fill='x', pady=10)
        
        # Hiển thị trạng thái robots
        robot_status_frame = tk.Frame(self.table_frame)
        robot_status_frame.pack(padx=10, pady=5, fill='x')
        
        self.robot1_status_label = tk.Label(
            robot_status_frame,
            text="Robot 1: Rảnh",
            font=('Arial', 10, 'bold'),
            fg='green'
        )
        self.robot1_status_label.pack(side='left', padx=5)
        
        self.robot2_status_label = tk.Label(
            robot_status_frame,
            text="Robot 2: Rảnh",
            font=('Arial', 10, 'bold'),
            fg='green'
        )
        self.robot2_status_label.pack(side='left', padx=5)
        
        self.table_listbox = tk.Listbox(self.table_frame, height=6, font=('Arial', 10))
        for i in range(1, 7):
            self.table_listbox.insert(tk.END, f"Bàn B{i}")
        self.table_listbox.pack(padx=10, pady=5, fill='x')
        
        self.serve_button = tk.Button(
            self.table_frame, 
            text="Phục vụ",
            font=('Arial', 12, 'bold'),
            bg='#4CAF50',
            fg='white',
            command=self.serve_table
        )
        self.serve_button.pack(padx=10, pady=10, fill='x')
        
        # Waypoints frame
        self.waypoints_frame = tk.LabelFrame(
            right_frame, 
            text="Waypoints", 
            font=('Arial', 12, 'bold'),
            padx=10
        )
        self.waypoints_frame.pack(fill='x', pady=(0, 10))
        
        # Listbox để hiển thị waypoints
        self.waypoints_listbox = tk.Listbox(self.waypoints_frame, height=10, font=('Arial', 10))
        self.waypoints_listbox.pack(padx=5, pady=5, fill='x')
        
        # Buttons frame
        waypoint_buttons_frame = tk.Frame(self.waypoints_frame)
        waypoint_buttons_frame.pack(fill='x', pady=5)
        
        self.btn_add_waypoint = tk.Button(
            waypoint_buttons_frame,
            text="Thêm điểm",
            command=self.toggle_add_waypoint,
            font=('Arial', 9),
            width=12
        )
        self.btn_add_waypoint.pack(side='left', padx=3)
        
        tk.Button(
            waypoint_buttons_frame,
            text="Xóa điểm",
            command=self.delete_waypoint,
            font=('Arial', 9),
            width=10
        ).pack(side='left', padx=3)
        
        tk.Button(
            waypoint_buttons_frame,
            text="Xóa tất cả",
            command=self.clear_waypoints,
            font=('Arial', 9),
            width=10
        ).pack(side='left', padx=3)
        
        # Run sequence button
        sequence_frame = tk.Frame(self.waypoints_frame)
        sequence_frame.pack(fill='x', pady=5)
        
        self.btn_run_sequence = tk.Button(
            sequence_frame,
            text="▶ Chạy chuỗi",
            command=self.run_sequence,
            font=('Arial', 10, 'bold'),
            bg='#2196F3',
            fg='white',
            width=15
        )
        self.btn_run_sequence.pack(side='left', padx=5)
        
        self.btn_stop_sequence = tk.Button(
            sequence_frame,
            text="⬛ Dừng",
            command=self.stop_sequence,
            font=('Arial', 10, 'bold'),
            bg='#F44336',
            fg='white',
            width=10,
            state='disabled'
        )
        self.btn_stop_sequence.pack(side='left', padx=5)
        
        # Robot Goal Frame with 2 columns
        goal_frame = tk.LabelFrame(
            right_frame,
            text="Robot Status",
            font=('Arial', 12, 'bold'),
            padx=5, pady=5
        )
        goal_frame.pack(fill='x', pady=10)

        # Thêm radio button chọn robot vào đầu goal_frame
        self.selected_goal_robot = tk.StringVar(value="robot1")
        radio_goal_frame = tk.Frame(goal_frame)
        radio_goal_frame.pack(fill='x', pady=(0, 5))
        tk.Label(radio_goal_frame, text="Select", font=('Arial', 10, 'bold')).pack(side='left', padx=(0, 8))
        tk.Radiobutton(radio_goal_frame, text="Robot 1", variable=self.selected_goal_robot, value="robot1", font=('Arial', 10)).pack(side='left', padx=10)
        tk.Radiobutton(radio_goal_frame, text="Robot 2", variable=self.selected_goal_robot, value="robot2", font=('Arial', 10)).pack(side='left', padx=10)
        
        # Create 2 columns for 2 robots' goals
        goal1_col = tk.Frame(goal_frame)
        goal1_col.pack(side='left', fill='both', expand=True, padx=5)
        
        goal2_col = tk.Frame(goal_frame)
        goal2_col.pack(side='right', fill='both', expand=True, padx=5)
        
        # Robot 1 goal
        tk.Label(goal1_col, text="Robot 1", font=('Arial', 10, 'bold'), fg='green').pack()
        self.goal_point_label = tk.Label(
            goal1_col,
            text="Goal: (None, None)",
            anchor='w',
            font=('Arial', 9)
        )
        self.goal_point_label.pack(fill='x', pady=2)
        
        
        self.goal_status_label = tk.Label(
            goal1_col,
            text="Status: N/A",
            anchor='w',
            font=('Arial', 9, 'bold'),
        )
        self.goal_status_label.pack(fill='x', pady=2)
        self.dist_to_goal_label = tk.Label(goal1_col, text="Distance to Goal: N/A", anchor='w', font=('Arial', 9))
        self.dist_to_goal_label.pack(fill='x', pady=2)
        
        # Robot 2 goal
        tk.Label(goal2_col, text="Robot 2", font=('Arial', 10, 'bold'), fg='purple').pack()
        self.goal_point_label2 = tk.Label(
            goal2_col,
            text="Goal: (None, None)",
            anchor='w',
            font=('Arial', 9)
        )
        self.goal_point_label2.pack(fill='x', pady=2)
        
        self.goal_status_label2 = tk.Label(
            goal2_col,
            text="Status: N/A",
            anchor='w',
            font=('Arial', 9, 'bold'),
        )
        self.goal_status_label2.pack(fill='x', pady=2)
        
        self.dist_to_goal_label2 = tk.Label(goal2_col, text="Distance to Goal: N/A", anchor='w', font=('Arial', 9))
        self.dist_to_goal_label2.pack(fill='x', pady=2)
        
        tk.Label(goal1_col, text="Algorithm:", font=('Arial', 9)).pack(fill='x')
        tk.Label(goal2_col, text="Algorithm:", font=('Arial', 9)).pack(fill='x')
        
        self.algorithm_var1 = tk.StringVar(value="DWA")
        self.algorithm_dropdown1 = ttk.Combobox(
            goal1_col,
            textvariable=self.algorithm_var1,
            values=["DWA", "A*", "DWA + A*"],
            state='readonly',
            width=12,
            font=('Arial', 9)
        )
        self.algorithm_dropdown1.pack(fill='x')
        self.algorithm_dropdown1.bind('<<ComboboxSelected>>', self.on_algorithm_change1)
        
        self.algorithm_var2 = tk.StringVar(value="DWA")
        self.algorithm_dropdown2 = ttk.Combobox(
            goal2_col,
            textvariable=self.algorithm_var2,
            values=["DWA", "A*", "DWA + A*"],
            state='readonly',
            width=12,
            font=('Arial', 9)
        )
        self.algorithm_dropdown2.pack(fill='x')
        self.algorithm_dropdown2.bind('<<ComboboxSelected>>', self.on_algorithm_change2)
        
        auto_label = tk.LabelFrame(
            right_frame,
            text="Auto Mode",
            font=('Arial', 12, 'bold'),
            padx=5, pady=5
        )
        auto_label.pack(fill='x', pady=10)
        
        
        self.auto_mode_btn = tk.Button(
            auto_label,
            text="Auto Mode: OFF",
            command=self.toggle_auto_mode,
            font=('Arial', 10, 'bold'),
            bg='#F44336',
            fg='white',
        )
        self.auto_mode_btn.pack(pady=11, padx=12, fill='x')
        
        # === Bảng hiển thị các bàn đang yêu cầu phục vụ ===
        self.request_label = tk.LabelFrame(
            right_frame, 
            text="Bàn đang yêu cầu phục vụ", 
            font=('Arial', 12, 'bold')
        )
        self.request_label.pack(fill='both', pady=10)
        
        row = tk.Frame(self.request_label)
        row.pack(fill='x', pady=5)
        
        self.state_label1 = tk.Label(
            row,
            text=f" N/A",
            font=('Arial', 9)
        )
        self.state_label1.grid(row=0, column=0, pady=2, sticky='n', padx=20)

        
        self.state_label2 = tk.Label(
            row,
            text=f"N/A",
            font=('Arial', 9),
        )
        self.state_label2.grid(row=0, column=1, pady=2, sticky='n', padx=20)
        
        self.request_listbox = tk.Listbox(
            self.request_label, height=8, 
            font=('Arial', 10), fg='black',
        )
        self.request_listbox.pack(fill='both', pady=12, padx=10, expand=True)
        # Gọi cập nhật lần đầu
        self.update_request_listbox()
      
        
        self.obstacles.add_rectangle(-5, 10, 3, 3, color='green')
        self.obstacles.add_rectangle(5, 10, 3, 3, color='green')
        self.obstacles.add_rectangle(-5, 0, 3, 3, color='green')
        self.obstacles.add_rectangle(5, 0, 3, 3, color='green')
        self.obstacles.add_rectangle(-5, -10, 3, 3, color='green')
        self.obstacles.add_rectangle(5, -10, 3, 3, color='green')

        
        self.obstacles.add_circle(0, 11.5, 1.2, color='red', label='B1', is_obs=False)
        self.obstacles.add_circle(10, 11.5, 1.2, color='red', label='B2', is_obs=False)
        self.obstacles.add_circle(0, 1.5, 1.2, color='red', label='B3', is_obs=False)
        self.obstacles.add_circle(10, 1.5, 1.2, color='red', label='B4', is_obs=False)
        self.obstacles.add_circle(0, -8.5, 1.2, color='red', label='B5', is_obs=False)
        self.obstacles.add_circle(10, -8.5, 1.2, color='red', label='B6', is_obs=False)
        
        self.obstacles.add_rectangle(-18, -5, 2, 10, color='#8B4513', label="Service Area")
        
        self.obstacles.add_rectangle(-20, -20, 40, 0.5, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(-20, 19.5, 40, 0.5, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(-20, -20, 0.5, 40, color='black', linewidth=0.0)
        self.obstacles.add_rectangle(19.5, -20, 0.5, 40, color='black', linewidth=0.0)
        
        for obs in self.obstacles.obstacles:
            if obs['label'] == 'Service Area':
                obs['label'] = None
                self.table_service_area = obs
            elif obs['label'] == 'H1':
                self.robot1.parking = obs
            elif obs['label'] == 'H2':
                self.robot2.parking = obs
        
        self.persons = []
        for i in range(self.num_persons):
            ps = Person(obstacles=self.obstacles)
            self.obstacles.obstacles.append(ps.get_obs())
            self.persons.append(ps)
            self.ax.add_patch(ps.arrow)
        
        self.robots = []
        robot = Person(self.robot1.x, self.robot1.y, radius=1.5, color=None, obstacles=self.obstacles)
        self.robots.append(robot.get_obs('car1'))
        robot = Person(self.robot2.x, self.robot2.y, radius=1.5, color=None, obstacles=self.obstacles)
        self.robots.append(robot.get_obs('car2'))
        self.obstacles.obstacles.append(self.robots[0])
        self.obstacles.obstacles.append(self.robots[1])
        self.obstacles.draw_all(self.ax)
        
        self.robot1.set_position(-14, 5)
        self.robot2.set_position(-14, -5)
        
        self.robot1.draw(self.ax)
        self.robot2.draw(self.ax)
        
        self.ax.legend(loc='upper left', fontsize=8)
        
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.canvas.mpl_connect('button_press_event', self.onclick)
        self.ani = FuncAnimation(self.fig, self.update, interval=100, blit=False, cache_frame_data=False)
    
    def on_key(self, event):
        robot = self.selected_goal_robot.get()
        if robot == 'robot1':
            robot = self.robot1
        else:
            robot = self.robot2
        if event.key == 'up':
            robot.forward()
        elif event.key == 'down':
            robot.backward()
        elif event.key == 'left':
            robot.turn_left()
        elif event.key == 'right':
            robot.turn_right()
        elif event.key == ' ':
            robot.stop()
            
        robot.mode = 'control'
        
    def reset_robot(self):
        """Reset robot và xóa goal"""
        self.robot1.reset(-14, 5)
        self.robot2.reset(-14, -5)
        # Đặt robot 2 ở vị trí khác để không trùng với robot 1
        self.goal_marker1.set_data([], [])
        self.goal_marker2.set_data([], [])
        self.clear_waypoints()
        self.astar_path_line1.set_data([], [])
        self.astar_path_line2.set_data([], [])
        self.global_path1 = None
        self.global_path2 = None
        self.current_waypoint_idx1 = 0
        self.current_waypoint_idx2 = 0
        self.goal_point_label.config(text="Goal: (None, None)")
        self.goal_status_label.config(text="Status: N/A", fg='black')
        self.goal_point_label2.config(text="Goal: (None, None)")
        self.goal_status_label2.config(text="Status: N/A", fg='black')
        self.canvas.draw_idle()
        self.toggle_auto_mode()  # Tắt chế độ tự động nếu đang bật
        self.request_queue.clear()
        self.update_request_listbox()
        if self.ser_robot1 is not None:
            self.ser_robot1.set_facecolor('red')   
            self.ser_robot1 = None
        if self.ser_robot2 is not None:
            self.ser_robot2.set_facecolor('red')
            self.ser_robot2 = None
            
        self.robot1.table = None
        self.robot2.table = None
        self.robot1.task = 'idle'
        self.robot2.task = 'idle'
    
    def get_available_robot(self):
        if self.selected_goal_robot.get() == 'robot1':
            return self.robot1, 'Robot 1'
        elif self.selected_goal_robot.get() == 'robot2':
            return self.robot2, 'Robot 2'
    
    def toggle_add_waypoint(self):
        """Bật/tắt chế độ thêm waypoint bằng click"""
        self.add_waypoint_mode = not self.add_waypoint_mode
        if self.add_waypoint_mode:
            self.btn_add_waypoint.config(bg='#4CAF50', fg='white')
            print("Chế độ thêm waypoint: BẬT")
        else:
            self.btn_add_waypoint.config(bg='SystemButtonFace', fg='black')
            print("Chế độ thêm waypoint: TẮT")
    
    def add_waypoint(self, x, y):
        """Thêm waypoint vào danh sách"""
        self.waypoints.append((x, y))
        self.update_waypoints_display()
        print(f"Đã thêm waypoint {len(self.waypoints)-1}: ({x:.1f}, {y:.1f})")
    
    def delete_waypoint(self):
        """Xóa waypoint được chọn"""
        selection = self.waypoints_listbox.curselection()
        if selection:
            idx = selection[0]
            del self.waypoints[idx]
            self.update_waypoints_display()
            print(f"Đã xóa waypoint {idx}")
    
    def clear_waypoints(self):
        """Xóa tất cả waypoints"""
        self.waypoints = []
        self.update_waypoints_display()
        print("Đã xóa tất cả waypoints")
    
    def update_waypoints_display(self):
        """Cập nhật hiển thị waypoints"""
        self.waypoints_listbox.delete(0, tk.END)
        for i, (x, y) in enumerate(self.waypoints):
            self.waypoints_listbox.insert(tk.END, f"{i}: ({x:.1f}, {y:.1f})")
        
        
        
        # Xóa các text annotation cũ
        for text in self.waypoint_texts:
            text.remove()
        self.waypoint_texts.clear()
        
        # Xóa các marker objects cũ
        for marker in self.waypoint_marker_objects:
            marker.remove()
        self.waypoint_marker_objects.clear()
        
        # Cập nhật markers trên plot
        if self.waypoints:
            wp_array = np.array(self.waypoints)
            
            # Vẽ waypoints với màu khác nhau: cam cho chưa qua, xám cho đã qua
            for i, (x, y) in enumerate(self.waypoints):
                # Xác định màu dựa trên vị trí trong sequence
                if self.running_sequence and i < self.current_seq_idx:
                    # Waypoint đã qua - màu xám
                    color = 'gray'
                    edge_color = 'gray'
                else:
                    # Waypoint chưa qua - màu cam
                    color = 'orange'
                    edge_color = 'orange'
                
                # Vẽ marker cho waypoint
                marker, = self.ax.plot(x, y, 'o', color=color, markersize=8)
                self.waypoint_marker_objects.append(marker)
                
                # Thêm số thứ tự cho mỗi waypoint
                text = self.ax.text(x, y + 0.5, str(i), 
                                   fontsize=8, color=edge_color, 
                                   ha='center', va='bottom',
                                   fontweight='bold',
                                   bbox=dict(boxstyle='round,pad=0.3', 
                                           facecolor='white', 
                                           edgecolor=edge_color,
                                           alpha=0.7))
                self.waypoint_texts.append(text)
        
        self.canvas.draw_idle()
    
    def run_sequence(self):
        """Chạy chuỗi waypoints"""
        mode1 = self.planning_mode1
        mode2 = self.planning_mode2

        if not self.waypoints:
            print("Chưa có waypoints!")
            return
        
        # Lấy robot rảnh
        robot, robot_name = self.get_available_robot()
        if robot is None:
            print("Không thể chạy chuỗi - cả 2 robot đang bận!")
            return
        self.toggle_add_waypoint()
        self.sequence_robot = robot
        self.last_requested_robot = robot
        
        self.running_sequence = True
        self.current_seq_idx = 0
        self.btn_run_sequence.config(state='disabled')
        self.btn_stop_sequence.config(state='normal')
        
        # Set goal đầu tiên
        x, y = self.waypoints[0]
        self.sequence_robot.set_goal(x, y)
        self.sequence_robot.mode = 'auto'
        
        start = (self.sequence_robot.x, self.sequence_robot.y)
        goal = (x, y)
        
        # Sử dụng đúng marker cho từng robot
        if self.sequence_robot == self.robot1:
            if self.planning_mode1 == 'astar':
                self.global_path1 = self.astar1.plan(start, goal)
                if self.global_path1 is not None and len(self.global_path1) > 0:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                self.current_waypoint_idx1 = 0
            elif mode1 == 'hybrid':
                self.global_path1 = []
                self.global_path1 = self.hybrid1.plan(start, goal)
                if self.global_path1 is not None and len(self.global_path1) > 0:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                self.current_waypoint_idx1 = 0
        else:
            if mode2 == 'astar':
                self.global_path2 = self.astar2.plan(start, goal)
                if self.global_path2 is not None and len(self.global_path2) > 0:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                self.current_waypoint_idx2 = 0
            elif mode2 == 'hybrid':
                self.global_path2 = []
                self.global_path2 = self.hybrid2.plan(start, goal)
                if self.global_path2 is not None and len(self.global_path2) > 0:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                self.current_waypoint_idx2 = 0
        
        # Cập nhật goal label cho robot đang chạy sequence
        if self.sequence_robot == self.robot1:
            self.goal_point_label.config(text=f"WP 0: ({x:.1f}, {y:.1f})")
            self.goal_status_label.config(text="Status: Chạy chuỗi", fg='Orange')
        else:
            self.goal_point_label2.config(text=f"WP 0: ({x:.1f}, {y:.1f})")
            self.goal_status_label2.config(text="Status: Chạy chuỗi", fg='Orange')
        
        print(f"{robot_name} bắt đầu chạy chuỗi {len(self.waypoints)} waypoints")
    
    def stop_sequence(self):
        """Dừng chạy chuỗi"""
        self.running_sequence = False
        if self.sequence_robot:
            self.sequence_robot.stop()
            self.sequence_robot.mode = 'control'
        self.btn_run_sequence.config(state='normal')
        self.btn_stop_sequence.config(state='disabled')
        print("Đã dừng chạy chuỗi")
    
    def serve_table(self, selection=None, robot=None, robot_name=None):
        if selection is None:
            selection = self.table_listbox.curselection()
            if not selection:
                print("Chưa chọn bàn!")
                return

            table_idx = selection[0]
            table_name = f"B{table_idx + 1}"
        else:
            table_name = selection

        table_positions = {
            'B1': (0, 11.5),
            'B2': (10, 11.5),
            'B3': (0, 1.5),
            'B4': (10, 1.5),
            'B5': (0, -8.5),
            'B6': (10, -8.5)
        }

        obs_ser = None
        x, y = table_positions[table_name]
        for obs in self.obstacles.obstacles:
            if obs['label'] == table_name:
                obs_ser = obs['shape']

        # Lấy robot theo radio button
        if robot is None and robot_name is None:
            if self.selected_goal_robot.get() == 'robot1':
                robot = self.robot1
                robot_name = 'Robot 1'
                if self.ser_robot1 is not None:
                    self.ser_robot1.set_facecolor('red')
                self.ser_robot1 = obs_ser
                self.ser_robot1.set_facecolor('yellow')
            else:
                robot = self.robot2
                robot_name = 'Robot 2'
                if self.ser_robot2 is not None:
                    self.ser_robot2.set_facecolor('red')
                self.ser_robot2 = obs_ser
                self.ser_robot2.set_facecolor('yellow') 
        else:
            if robot_name == 'Robot 1':
                if self.ser_robot1 is not None:
                    self.ser_robot1.set_facecolor('red')
                self.ser_robot1 = obs_ser
                self.ser_robot1.set_facecolor('yellow')
            elif robot_name == 'Robot 2':
                if self.ser_robot2 is not None:
                    self.ser_robot2.set_facecolor('red')
                self.ser_robot2 = obs_ser
                self.ser_robot2.set_facecolor('yellow')
                
        robot.tabel = table_name   
        if robot_name == 'Robot 1':
            self.goal_marker1.set_data([x], [y])
            self.goal_point_label.config(text=f"Goal: {table_name} ({x:.1f}, {y:.1f})")
            self.goal_status_label.config(text="Đang phục vụ", fg='orange')
        elif robot_name == 'Robot 2':
            self.goal_marker2.set_data([x], [y])
            self.goal_point_label2.config(text=f"Goal: {table_name} ({x:.1f}, {y:.1f})")
            self.goal_status_label2.config(text="Đang phục vụ", fg='orange')
            
        mode = self.planning_mode1 if robot == self.robot1 else self.planning_mode2
        print(f"{robot_name} phục vụ {table_name} - mode = {mode}")

        start = (robot.x, robot.y)
        goal = (x, y)

        # ---------- A* ----------
        if mode == 'astar':
            if robot == self.robot1:
                self.global_path1 = self.astar1.plan(start, goal)
                if self.global_path1 is not None:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                    self.current_waypoint_idx1 = 0
                else:
                    self.astar_path_line1.set_data([], [])
            else:
                self.global_path2 = self.astar2.plan(start, goal)
                if self.global_path2 is not None:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                    self.current_waypoint_idx2 = 0
                else:
                    self.astar_path_line2.set_data([], [])

        # ---------- HYBRID ----------
        elif mode == 'hybrid':
            if robot == self.robot1:
                self.global_path1 = self.hybrid1.plan(start, goal)
                if self.global_path1 is not None:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                    self.current_waypoint_idx1 = 0
                else:
                    self.astar_path_line1.set_data([], [])
            else:
                self.global_path2 = self.hybrid2.plan(start, goal)
                if self.global_path2 is not None:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                    self.current_waypoint_idx2 = 0
                else:
                    self.astar_path_line2.set_data([], [])

        # ---------- DWA ----------
        else:
            if robot == self.robot1:
                self.global_path1 = None
            else:
                self.global_path2 = None

        # Set goal & mode
        robot.set_goal(x, y)
        robot.mode = 'auto'

        

        self.canvas.draw_idle()

    
    def onclick(self, event, robot=None, robot_name=None):
        # Chọn robot
        if robot is None and robot_name is None:
            if self.selected_goal_robot.get() == 'robot1':
                robot = self.robot1
                robot_name = 'Robot 1'
            else:
                robot = self.robot2
                robot_name = 'Robot 2'
            
        if event.inaxes == 'rthome':
            if robot_name == 'Robot 1':
                x, y = -14, 5
                self.return_home_robot = self.robot1
            elif robot_name == 'Robot 2':
                x, y = -14, -5
                self.return_home_robot = self.robot2
        elif event.inaxes != self.ax:
            return
        else:
            x, y = event.xdata, event.ydata
            
        
        if robot_name == 'Robot 1':
            self.goal_point_label.config(text=f"Goal: ({x:.2f}, {y:.2f})")
        elif robot_name == 'Robot 2':
            self.goal_point_label2.config(text=f"Goal: ({x:.2f}, {y:.2f})")


        # Thêm waypoint
        if self.add_waypoint_mode:
            self.add_waypoint(x, y)
            return


        mode = self.planning_mode1 if robot == self.robot1 else self.planning_mode2
        print(f"{robot_name} set goal ({x:.2f}, {y:.2f}) - mode = {mode}")

        start = (robot.x, robot.y)
        goal = (x, y)

        # ---------- A* ----------
        if mode == 'astar':
            if robot == self.robot1:
                self.global_path1 = self.astar1.plan(start, goal)
                if self.global_path1 is not None:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                    self.current_waypoint_idx1 = 0
                else:
                    self.astar_path_line1.set_data([], [])
            else:
                self.global_path2 = self.astar2.plan(start, goal)
                if self.global_path2 is not None:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                    self.current_waypoint_idx2 = 0
                else:
                    self.astar_path_line2.set_data([], [])

        # ---------- HYBRID ----------
        elif mode == 'hybrid':
            if robot == self.robot1:
                self.global_path1 = self.hybrid1.plan(start, goal)
                if self.global_path1 is not None:
                    self.astar_path_line1.set_data(
                        self.global_path1[:, 0],
                        self.global_path1[:, 1]
                    )
                    self.current_waypoint_idx1 = 0
                else:
                    self.astar_path_line1.set_data([], [])
            else:
                self.global_path2 = self.hybrid2.plan(start, goal)
                if self.global_path2 is not None:
                    self.astar_path_line2.set_data(
                        self.global_path2[:, 0],
                        self.global_path2[:, 1]
                    )
                    self.current_waypoint_idx2 = 0
                else:
                    self.astar_path_line2.set_data([], [])

        # ---------- DWA ----------
        else:
            if robot == self.robot1:
                self.global_path1 = None
            else:
                self.global_path2 = None

        robot.set_goal(x, y)
        robot.mode = 'auto'

        if robot == self.robot1:
            self.goal_marker1.set_data([x], [y])
            self.goal_point_label.config(text=f"Goal: ({x:.2f}, {y:.2f})")
            self.goal_status_label.config(text="Đang di chuyển", fg='orange')
        else:
            self.goal_marker2.set_data([x], [y])
            self.goal_point_label2.config(text=f"Goal: ({x:.2f}, {y:.2f})")
            self.goal_status_label2.config(text="Đang di chuyển", fg='orange')

        self.canvas.draw_idle()

    
    def update(self, frame):
        mode1 = self.planning_mode1
        mode2 = self.planning_mode2

        for ps in self.persons:
            ps.move(self.robot1.dt)
        
        # Scan cho cả 2 robot
        _, _ = self.lidar.scan(
            self.robot1.x, 
            self.robot1.y, 
            self.robot1.theta, 
            self.obstacles.obstacles,
            'circle-car1'
        )
        
        _, _ = self.lidar2.scan(
            self.robot2.x, 
            self.robot2.y, 
            self.robot2.theta, 
            self.obstacles.obstacles,
            'circle-car2'
        )
        
        # Cập nhật path lines
        self.path_line.set_data(self.robot1.path_x, self.robot1.path_y)
        self.path_line2.set_data(self.robot2.path_x, self.robot2.path_y)
        
        # Cập nhật trạng thái robots
        if self.robot1.mode == 'auto':
            self.robot1_status_label.config(text="Robot 1: Bận", fg='red')
        else:
            self.robot1_status_label.config(text="Robot 1: Rảnh", fg='green')
        
        if self.robot2.mode == 'auto':
            self.robot2_status_label.config(text="Robot 2: Bận", fg='red')
        else:
            self.robot2_status_label.config(text="Robot 2: Rảnh", fg='green')
        
        if self.robot1.task == 'serving':
            text1 = f"Robot 1 đang phục vụ {self.robot1.table}"
        elif self.robot1.task == 'return_home':
            text1 = f"Robot 1 đang về HOME"
        elif self.robot1.task == 'idle':
            text1 = f"Robot 1 trạng thái: IDLE"
        else:
            text1 = f"=N/A"
        
        if self.robot2.task == 'serving':
            text2 = f"Robot 2 đang phục vụ {self.robot2.table}"
        elif self.robot2.task == 'return_home':
            text2 = f"Robot 2 đang về HOME"
        elif self.robot2.task == 'idle':
            text2 = f"Robot 2 trạng thái: IDLE"
        else:
            text2 = f"=N/A"
        
        self.state_label1.config(text=text1)
        self.state_label2.config(text=text2)
        
        if self.auto:
            if random.random() < 0.1:   # 10% xác suất
                self.generate_request()
            self.scheduler()
        
        
        # if self.robot1.task == 'return_home':
        #     self.table_service_area['shape'].set_facecolor('red')
        # if self.robot2.task == 'return_home':
        #     self.table_service_area['shape'].set_facecolor('red')
        
        
        # Xử lý robot 1
        
        if self.robot1.mode == 'auto':
            if self.robot1.x_goal is not None and self.robot1.y_goal is not None:
                dist_to_goal = np.hypot(
                    self.robot1.x_goal - self.robot1.x, 
                    self.robot1.y_goal - self.robot1.y
                )
                
                if dist_to_goal < MIN_DIST_TO_GOAL:
                    self.robot1.stop()

                    # === TRƯỜNG HỢP 1: vừa phục vụ xong bàn ===
                    if self.robot1.task == 'serving':
                        # đổi màu bàn (GIỮ NGUYÊN HÀNH VI CŨ)
                        if self.ser_robot1 is not None:
                            self.ser_robot1.set_facecolor('red')
                            self.ser_robot1 = None

                        # tự động quay về HOME
                        self.on_reach_table(robot=self.robot1, robot_name='Robot 1')
                        
                        return   # không chạy tiếp

                    # === TRƯỜNG HỢP 2: đã về HOME ===
                    if self.robot1.task == 'return_home':
                        self.robot1.task = 'idle'
                        self.robot1.mode = 'control'
                        self.robot1.parking['shape'].set_facecolor('green')  
                        print("Robot 1 đã về HOME, sẵn sàng nhận đơn")

                                        
                        
                    self.goal_status_label.config(text="Status: Đã đến", fg='green')
                    self.astar_path_line1.set_data([], [])
                    self.global_path1 = None
                    self.robot1.mode = 'control'
                    print("Reached goal")
                else:
                    local_goal = (self.robot1.x_goal, self.robot1.y_goal)
                    if mode1 == 'astar' and self.global_path1 is not None and len(self.global_path1) > 0:
                        # Mode A* thuần - dùng PureAstarPlanner
                        v_l, v_r, status = self.astar1.step()
                        if status == 'waiting':
                            self.robot1.stop()
                            self.astar_wait_counter1 += 1
                            if self.astar_wait_counter1 > 20:
                                print("A* kẹt quá lâu → chuyển DWA")
                                self.global_path1 = None
                                self.astar_path_line1.set_data([], [])
                                self.robot1.mode = 'auto'
                                self.astar_wait_counter1 = 0
                                self.planning_mode1 = 'dwa'
                                self.algorithm_var1.set("DWA")
                                self.on_algorithm_change1()
                                
                                return
                            start = (self.robot1.x, self.robot1.y)
                            goal = (self.robot1.x_goal, self.robot1.y_goal)
                            self.global_path1 = self.astar1.plan(start, goal)
                            if self.global_path1 is not None and len(self.global_path1) > 0:
                                self.astar_path_line1.set_data(
                                    self.global_path1[:, 0],
                                    self.global_path1[:, 1]
                                )
                            self.goal_status_label.config(text="Status: A* - Chờ vật cản", fg='red')
                        elif status == 'moving':
                            self.robot1.set_angular_verlocity(v_l, v_r)
                            self.goal_status_label.config(text="Status: Đang đi (A*)", fg='Orange')
                        elif status == 'reached':
                            self.robot1.stop()
                            self.goal_status_label.config(text="Status: Đã đến", fg='green')
                            self.astar_path_line1.set_data([], [])
                            self.global_path1 = None
                        else:
                            self.robot1.stop()
                            self.goal_status_label.config(text="Status: Không có đường!", fg='red')
                    elif mode1 == 'hybrid' and self.global_path1 is not None and len(self.global_path1) > 0:
                        v_l, v_r = self.hybrid1.step()
                        if v_l is not None and v_r is not None:
                            self.robot1.set_angular_verlocity(v_l, v_r)
                            self.goal_status_label.config(text="Status: Đang đi (Hybrid)", fg='Orange')
                        else:
                            self.robot1.stop()
                            self.goal_status_label.config(text="Status: Không có đường!", fg='red')
                    elif mode1 == 'dwa':                        # DWA thực sự: dùng DWA_Planner
                        v_l, v_r = self.dwa.plan((self.robot1.x_goal, self.robot1.y_goal))
                        self.robot1.set_angular_verlocity(v_l, v_r)
                        self.goal_status_label.config(text="Status: Đang đi (DWA)", fg='Orange')
        
        # Xử lý robot 2
        if self.robot2.mode == 'auto':
            if self.robot2.x_goal is not None and self.robot2.y_goal is not None:
                dist_to_goal = np.hypot(
                    self.robot2.x_goal - self.robot2.x, 
                    self.robot2.y_goal - self.robot2.y
                )
                
                if dist_to_goal < MIN_DIST_TO_GOAL:
                    self.robot2.stop()

                    # === TRƯỜNG HỢP 1: vừa phục vụ xong bàn ===
                    if self.robot2.task == 'serving':
                        # đổi màu bàn (GIỮ NGUYÊN HÀNH VI CŨ)
                        if self.ser_robot2 is not None:
                            self.ser_robot2.set_facecolor('red')
                            self.ser_robot2 = None

                        # tự động quay về HOME
                        self.on_reach_table(robot=self.robot2, robot_name='Robot 2')
                        return   # không chạy tiếp

                    # === TRƯỜNG HỢP 2: đã về HOME ===
                    if self.robot2.task == 'return_home':
                        self.robot2.task = 'idle'
                        self.robot2.mode = 'control'
                        self.robot2.parking['shape'].set_facecolor('purple')


                        print("Robot 2 đã về HOME, sẵn sàng nhận đơn")
                    self.goal_status_label2.config(text="Status: Đã đến", fg='green')
                    self.astar_path_line2.set_data([], [])
                    self.global_path2 = None
                    self.robot2.mode = 'control'
                    print("Reached goal")
                else:
                    local_goal = (self.robot2.x_goal, self.robot2.y_goal)
                    if mode2 == 'astar' and self.global_path2 is not None and len(self.global_path2) > 0:
                        v_l, v_r, status = self.astar2.step()
                        if status == 'waiting':
                            self.robot2.stop()
                            self.astar_wait_counter2 += 1
                            if self.astar_wait_counter2 > 20:
                                print("A* kẹt quá lâu → chuyển DWA")
                                self.astar_path_line2.set_data([], [])
                                self.global_path2 = None
                                self.robot2.mode = 'auto'
                                self.astar_wait_counter2 = 0
                                self.planning_mode2 = 'dwa'
                                self.algorithm_var2.set("DWA")
                                self.on_algorithm_change2()
                                

                                return
                            start = (self.robot2.x, self.robot2.y)
                            goal = (self.robot2.x_goal, self.robot2.y_goal)
                            self.global_path2 = self.astar2.plan(start, goal)

                            if self.global_path2 is not None and len(self.global_path2) > 0:
                                self.astar_path_line2.set_data(
                                    self.global_path2[:, 0],
                                    self.global_path2[:, 1]
                                )

                            self.goal_status_label2.config(text="Status: A* - Chờ vật cản", fg='red')
                        elif status == 'moving':
                            self.robot2.set_angular_verlocity(v_l, v_r)
                            self.goal_status_label2.config(text="Status: Đang đi (A*)", fg='Orange')
                        elif status == 'reached':
                            self.robot2.stop()
                            self.goal_status_label2.config(text="Status: Đã đến", fg='green')
                            self.astar_path_line2.set_data([], [])
                            self.global_path2 = None
                            
                            if self.robot2.mode == 'return_home':
                                self.robot2.mode = 'control'
                                print("Robot 2 đã về nhà!")
                            
                        else:
                            self.robot2.stop()
                            self.goal_status_label2.config(text="Status: Không có đường!", fg='red')
                    elif mode2 == 'hybrid' and self.global_path2 is not None and len(self.global_path2) > 0:
                        v_l, v_r = self.hybrid2.step()
                        if v_l is not None and v_r is not None:
                            self.robot2.set_angular_verlocity(v_l, v_r)
                            self.goal_status_label2.config(text="Status: Đang đi (Hybrid)", fg='Orange')
                        else:
                            self.robot2.stop()
                            self.goal_status_label2.config(text="Status: Không có đường!", fg='red')
                    elif mode2 == 'dwa':                        
                        v_l, v_r = self.dwa2.plan((self.robot2.x_goal, self.robot2.y_goal))
                        self.robot2.set_angular_verlocity(v_l, v_r)
                        self.goal_status_label2.config(text="Status: Đang đi (DWA)", fg='Orange')
        
        # Xử lý sequence waypoints
        if self.running_sequence and self.sequence_robot:
            if self.sequence_robot.mode == 'control':  # Đã đến waypoint hiện tại
                self.current_seq_idx += 1
                if self.current_seq_idx < len(self.waypoints):
                    # Đi đến waypoint tiếp theo
                    x, y = self.waypoints[self.current_seq_idx]
                    self.sequence_robot.set_goal(x, y)
                    self.sequence_robot.mode = 'auto'
                    
                    
                    start = (self.sequence_robot.x, self.sequence_robot.y)
                    goal = (x, y)
                    # Sử dụng đúng marker cho từng robot
                    if self.sequence_robot == self.robot1:
                        if self.planning_mode1 == 'astar':
                            self.global_path1 = []
                            self.global_path1 = self.astar1.plan(start, goal)
                            if self.global_path1 is not None and len(self.global_path1) > 0:
                                self.astar_path_line1.set_data(
                                    self.global_path1[:, 0],
                                    self.global_path1[:, 1]
                                )
                            self.current_waypoint_idx1 = 0
                        elif self.planning_mode1 == 'hybrid':
                            self.global_path1 = []
                            self.global_path1 = self.hybrid1.plan(start, goal)
                            if self.global_path1 is not None and len(self.global_path1) > 0:
                                self.astar_path_line1.set_data(
                                    self.global_path1[:, 0],
                                    self.global_path1[:, 1]
                                )
                            self.current_waypoint_idx1 = 0
                    elif self.sequence_robot == self.robot2:
                        if self.planning_mode2 == 'astar':
                            self.global_path2 = []
                            self.global_path2 = self.astar2.plan(start, goal)
                            if self.global_path2 is not None and len(self.global_path2) > 0:
                                self.astar_path_line2.set_data(
                                    self.global_path2[:, 0],
                                    self.global_path2[:, 1]
                                )
                            self.current_waypoint_idx2 = 0
                        elif self.planning_mode2 == 'hybrid':
                            self.global_path2 = []
                            self.global_path2 = self.hybrid2.plan(start, goal)
                            if self.global_path2 is not None and len(self.global_path2) > 0:
                                self.astar_path_line2.set_data(
                                    self.global_path2[:, 0],
                                    self.global_path2[:, 1]
                                )
                            self.current_waypoint_idx2 = 0
                    
                    # Cập nhật goal label cho robot đang chạy sequence
                    if self.sequence_robot == self.robot1:
                        self.goal_point_label.config(text=f"WP {self.current_seq_idx}: ({x:.1f}, {y:.1f})")
                        self.goal_status_label.config(text="Status: Chạy chuỗi", fg='Orange')
                    else:
                        self.goal_point_label2.config(text=f"WP {self.current_seq_idx}: ({x:.1f}, {y:.1f})")
                        self.goal_status_label2.config(text="Status: Chạy chuỗi", fg='Orange')
                    
                    print(f"Đang đi đến waypoint {self.current_seq_idx}: ({x:.1f}, {y:.1f})")
                    
                    # Cập nhật màu waypoints khi robot đã đi qua
                    self.update_waypoints_display()
                else:
                    # Đã hoàn thành chuỗi
                    print("Đã hoàn thành chuỗi waypoints!")
                    self.stop_sequence()
        
        self.robot1.update_position()
        self.robot1.update_pose(self.ax)
        self.robot2.update_position()
        self.robot2.update_pose(self.ax)
        self.robots[0]['shape'].center = (self.robot1.x, self.robot1.y)
        self.robots[1]['shape'].center = (self.robot2.x, self.robot2.y)

        # Cập nhật status Robot 1
        self.pos_label.config(
            text=f"Pos: ({self.robot1.x:.2f}, {self.robot1.y:.2f})"
        )
        self.theta_label.config(
            text=f"Angle: {self.robot1.theta * 180 / 3.1416:.2f}°"
        )
        self.vel_label.config(
            text=f"V: {self.robot1.v:.2f} m/s"
        )
        self.omega_label.config(
            text=f"ω: {self.robot1.omega:.2f} rad/s"
        )
        self.obs_detect_label.config(
            text=f"Obs: {self.lidar.min_distance:.2f} m"
        )
        
        # Cảnh báo Robot 1
        if self.lidar.min_distance < self.robot1.safe_distance:
            self.warrning_label.config(text="DANGER!", fg='red')
            self.robot1.stop()
        elif self.lidar.min_distance < 2.0:
            self.warrning_label.config(text="Warning", fg='orange')
        else:
            self.warrning_label.config(text="Safe", fg='green')
        
        self.mode_label.config(text=f"Mode: {self.robot1.mode}")
        
        # Cập nhật distance to goal Robot 1
        if self.robot1.x_goal is not None and self.robot1.y_goal is not None:
            dist = np.hypot(self.robot1.x_goal - self.robot1.x, self.robot1.y_goal - self.robot1.y)
            self.dist_to_goal_label.config(text=f"Distance to Goal: {dist:.2f} m")
        else:
            self.dist_to_goal_label.config(text="Distance to Goal: N/A")
        
        # Cập nhật status Robot 2
        self.pos_label2.config(
            text=f"Pos: ({self.robot2.x:.2f}, {self.robot2.y:.2f})"
        )
        self.theta_label2.config(
            text=f"Angle: {self.robot2.theta * 180 / 3.1416:.2f}°"
        )
        self.vel_label2.config(
            text=f"V: {self.robot2.v:.2f} m/s"
        )
        self.omega_label2.config(
            text=f"ω: {self.robot2.omega:.2f} rad/s"
        )
        self.obs_detect_label2.config(
            text=f"Obs: {self.lidar2.min_distance:.2f} m"
        )
        
        # Cảnh báo Robot 2
        if self.lidar2.min_distance < self.robot2.safe_distance:
            self.warrning_label2.config(text="DANGER!", fg='red')
            self.robot2.stop()
        elif self.lidar2.min_distance < 2.0:
            self.warrning_label2.config(text="Warning", fg='orange')
        else:
            self.warrning_label2.config(text="Safe", fg='green')
        
        self.mode_label2.config(text=f"Mode: {self.robot2.mode}")
        
        # Cập nhật distance to goal Robot 2
        if self.robot2.x_goal is not None and self.robot2.y_goal is not None:
            dist = np.hypot(self.robot2.x_goal - self.robot2.x, self.robot2.y_goal - self.robot2.y)
            self.dist_to_goal_label2.config(text=f"Distance to Goal: {dist:.2f} m")
        else:
            self.dist_to_goal_label2.config(text="Distance to Goal: N/A")
        
        # Ẩn Lidar scan points
        self.lidar_scan_points.set_offsets(self.lidar.scan_points)
        self.lidar_scan_points2.set_offsets(self.lidar2.scan_points)
        
        self.canvas.draw_idle()
    
    def run(self):
        self.root.mainloop()

    def update_request_listbox(self):
        """Cập nhật danh sách bàn đang yêu cầu phục vụ lên giao diện."""
        self.request_listbox.delete(0, tk.END)
        for table in list(self.request_queue):
            self.request_listbox.insert(tk.END, table)