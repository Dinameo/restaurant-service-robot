import numpy as np
import matplotlib.patches as patches
import matplotlib.transforms as transforms

class Robot:
    def __init__(self, robot_length, robot_width, wheel_length, wheel_width, L, dt=0.1, color='green'):
        self.x = 0.0
        self.y = 0.0
        
        self.L = L
        self.dt = dt
        
        self.robot_length = robot_length
        self.robot_width = robot_width
        self.wheel_width = wheel_width
        self.wheel_length = wheel_length
        
        self.mode = 'control'
        self.v_l = 0.0
        self.v_r = 0.0
        self.v = 0.0
        self.omega = 0.0
        self.theta = 0.0
        self.task = None
        self.parking = None
        self.path_x = []
        self.path_y = []
        self.max_path_points = 500
        
        self.x_goal = None
        self.y_goal = None
        self.table = None
        self.safe_distance = max(self.robot_length, self.robot_width) / 2 + 0.3
        
        self.body = patches.Rectangle(
            (-self.robot_length / 2, -self.robot_width / 2),
            self.robot_length, self.robot_width,
            fill=True,
            facecolor=color,
            edgecolor='black',
            linewidth=2,
            zorder=5
        )
        self.left_wheel = patches.Rectangle(
            (-self.wheel_length / 2,  self.L/2 - self.wheel_width / 2),
            self.wheel_length,
            self.wheel_width,
            fill=True,
            facecolor='orange',
            edgecolor='black',
            linewidth=2,
            zorder=5
        )

        self.right_wheel = patches.Rectangle(
            (-self.wheel_length / 2, -self.L/2 - self.wheel_width / 2),
            self.wheel_length,
            self.wheel_width,
            fill=True,
            facecolor='orange',
            edgecolor='black',
            linewidth=2,
            zorder=5
        )

        
        
        self.arrow = patches.FancyArrowPatch(
            (0, 0),
            (0, 0),
            arrowstyle='->',
            color='red',
            mutation_scale=15,
            zorder=10
        )
        self.right_arrow = patches.FancyArrowPatch(
            (0, 0),
            (0, 0),
            arrowstyle='->',
            color='orange',
            mutation_scale=15,
            zorder=10
        )
        
        self.left_arrow = patches.FancyArrowPatch(
            (0, 0),
            (0, 0),
            arrowstyle='->',
            color='blue',
            mutation_scale=15,
            zorder=10
        )
        
        
    
        
    def update_position(self):
        self.v = (self.v_r + self.v_l) / 2.0
        self.omega = (self.v_r - self.v_l) / self.L
        
        self.x += self.v * np.cos(self.theta) * self.dt
        self.y += self.v * np.sin(self.theta) * self.dt
        
        self.path_x.append(self.x)
        self.path_y.append(self.y)
        
        if len(self.path_x) > self.max_path_points:
            self.path_x.pop(0)
            self.path_y.pop(0)
        
        self.theta += self.omega * self.dt
        self.theta = normalize_angle(self.theta)
        
        
        
        
    def draw(self, ax):
        if self.body not in ax.patches:
            ax.add_patch(self.body)
        if self.arrow not in ax.artists:
            ax.add_artist(self.arrow)
            
        if self.left_wheel not in ax.patches:
            ax.add_patch(self.left_wheel)
        if self.right_wheel not in ax.patches:
            ax.add_patch(self.right_wheel)
            
        if self.left_arrow not in ax.artists:
            ax.add_artist(self.left_arrow)
        if self.right_arrow not in ax.artists:
            ax.add_artist(self.right_arrow)
            
            
    def update_pose(self, ax, scale=1.3):
        transform = transforms.Affine2D().rotate(self.theta).translate(self.x, self.y) + ax.transData
        self.arrow.set_positions(
            (0, 0),
            (self.v*scale, 0)
        )
        self.left_arrow.set_positions(
            (0, self.L/2),
            (self.v_l*scale, self.L/2)
        )
        self.right_arrow.set_positions(
            (0, -self.L/2),
            (self.v_r*scale, -self.L/2)
        )
        
        self.right_arrow.set_transform(transform)
        self.left_arrow.set_transform(transform)
        
        self.arrow.set_transform(transform)
        self.body.set_transform(transform)
        self.left_wheel.set_transform(transform)
        self.right_wheel.set_transform(transform)
    def set_position(self, x, y, theta=None):
        self.x = x
        self.y = y      
        
        if theta is not None:
            self.theta = theta  
    def forward(self):
        self.set_angular_verlocity(2.0, 2.0)
    def backward(self):
        self.set_angular_verlocity(-2.0, -2.0)
    def turn_left(self):
        self.set_angular_verlocity(0.5, 1.5)
    def turn_right(self):
        self.set_angular_verlocity(1.5, 0.5)
        
    def stop(self):
        self.set_angular_verlocity(0.0, 0.0)
        
    
        
    def set_angular_verlocity(self, v_l, v_r):
        self.v_l = v_l
        self.v_r = v_r
    
                    
    def reset(self, x=-14, y=0.0, theta=0.0):
        self.x = x
        self.y = y
        self.theta = theta
        self.v_l = 0.0
        self.v_r = 0.0
        self.v = 0.0
        self.omega = 0.0
        self.path_x = []
        self.path_y = []
        self.x_goal = None
        self.y_goal = None
        self.mode = 'control'
        
    def set_goal(self, x_goal, y_goal):
        self.x_goal = x_goal
        self.y_goal = y_goal

def normalize_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


