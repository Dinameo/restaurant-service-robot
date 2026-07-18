import matplotlib.patches as patches
import numpy as np

from matplotlib.patches import FancyArrowPatch
class Person:
    """
    Represents a moving person in the simulation.
    The person moves randomly within specified limits and avoids obstacles.
    """
    
    def __init__(self, x=None, y=None, v=0.8, radius=0.8, change_theta_time=9.0, 
                 color='blue', xlim=(-19.0, 19.0), ylim=(-19.0, 19.0), obstacles=None, arrow_len=1.4):
        """
        Initialize a Person object.
        
        Args:
            x, y: Initial position (if None, random position is chosen)
            v: Speed of movement
            radius: Radius of the person (for collision detection)
            change_theta_time: Time interval for changing direction
            color: Color of the person circle
            xlim, ylim: Movement boundaries
            obstacles: Obstacles object to check collisions
        """
        self.xlim = xlim
        self.ylim = ylim
        self.radius = radius
        self.speed = v
        self.theta = np.random.uniform(-np.pi, np.pi)
        self.change_theta_time = change_theta_time
        self.obstacles = obstacles
        
        self.arrow_len = arrow_len
        # Set visual properties
        if color is None:
            self.alpha = 0.0
            self.linewidth = 0.0
            self.color = None
        else:
            self.alpha = 0.8
            self.linewidth = 1.5
            self.color = color
        
        # Set position (random if not specified)
        if x is None or y is None:
            self.x, self.y = self._find_valid_random_position()
        else:
            self.x, self.y = x, y
            self._normalize_position()
        
        # Create visual patch
        self.patch = patches.Circle(
            (self.x, self.y),
            self.radius,
            facecolor=self.color,
            edgecolor='black',
            linewidth=self.linewidth,
            alpha=self.alpha,
        )
        self.arrow = FancyArrowPatch(
            (self.x + self.radius * np.cos(self.theta), self.y + self.radius * np.sin(self.theta)),
            (self.x + self.radius * np.cos(self.theta), self.y + self.radius * np.sin(self.theta)),
            arrowstyle='->',
            color='red',
            mutation_scale=15,
            zorder=10
        )
        
        
    
    def get_obs(self, type='person'):
        """Return obstacle representation for collision detection."""
        return {
            'shape': self.patch, 
            'type': f"circle-{type}",
            'obs': True,
            'label': None
        }
    
    def move(self, dt):
        """
        Update person position based on current velocity and direction.
        Randomly changes direction at intervals and avoids obstacles.
        """
        # Change direction randomly at intervals
        if self.change_theta_time <= 0:
            self.change_theta_time = np.random.uniform(5.0, 10.0)
            self.theta += np.random.uniform(-np.pi, np.pi)
            self.theta = self._normalize_angle(self.theta)
        
        self.change_theta_time -= dt
        
        # Calculate new position
        new_x = self.x + self.speed * np.cos(self.theta) * dt
        new_y = self.y + self.speed * np.sin(self.theta) * dt
        
        # Check if new position is valid (no collision)
        if self._is_position_valid(new_x, new_y):
            # Move to new position
            self.x = new_x
            self.y = new_y
            self._normalize_position()
        else:
            # Collision detected - change direction immediately
            self.theta = np.random.uniform(-np.pi, np.pi)
            self.change_theta_time = np.random.uniform(5.0, 10.0)
        
        # Update visual
        self.patch.center = (self.x, self.y)
        self.arrow.set_positions(
            (self.x + self.radius * np.cos(self.theta), self.y + self.radius * np.sin(self.theta)),
            (self.x + self.radius * np.cos(self.theta) + self.arrow_len * np.cos(self.theta), self.y + self.radius * np.sin(self.theta) + self.arrow_len * np.sin(self.theta)),
        )
        
    
    def _find_valid_random_position(self, max_attempts=100):
        """
        Find a random position that doesn't collide with obstacles.
        
        Args:
            max_attempts: Maximum number of random attempts
            
        Returns:
            (x, y) tuple of valid position
        """
        safety_margin = 0.5  # Extra space around obstacles
        
        for _ in range(max_attempts):
            x = np.random.uniform(self.xlim[0] + self.radius, 
                                 self.xlim[1] - self.radius)
            y = np.random.uniform(self.ylim[0] + self.radius, 
                                 self.ylim[1] - self.radius)
            
            if self._is_position_valid(x, y, safety_margin):
                return x, y
        
        # Fallback: return center position if no valid position found
        print("Warning: Could not find valid random position after max attempts. Using center.")
        return 0.0, 0.0
    
    def _is_position_valid(self, x, y, safety_margin=0.0):
        """
        Check if position (x, y) is valid (not colliding with obstacles).
        
        Args:
            x, y: Position to check
            safety_margin: Extra distance from obstacles (default: 0.0)
            
        Returns:
            True if position is valid, False otherwise
        """
        if self.obstacles is None:
            return True
        
        # Check boundaries first
        if not (self.xlim[0] + self.radius <= x <= self.xlim[1] - self.radius):
            return False
        if not (self.ylim[0] + self.radius <= y <= self.ylim[1] - self.radius):
            return False
        
        check_radius = self.radius + safety_margin
        
        for obs in self.obstacles.obstacles:
            shape = obs['shape']
            obs_type = obs['type']
            obs_label = obs.get('label', None)
            
            # Skip self - don't check collision with own patch
            if hasattr(self, 'patch') and shape is self.patch:
                continue
            
            # Check if this is a table (B1-B6)
            is_table = obs_label is not None and obs_label.startswith('B')
            
            # For tables: MUST avoid even if obs=False
            if is_table:
                cx, cy = shape.center
                obstacle_radius = shape.radius
                distance = np.hypot(x - cx, y - cy)
                # Strict collision check for tables - no passage allowed
                # Use actual radius sum without extra margin for smoother movement
                if distance < (check_radius + obstacle_radius):
                    return False
                continue
            
            # Skip non-obstacle markers (but we already handled tables above)
            if not obs.get('obs', True):
                continue
            
            # For person-type obstacles: reduce collision distance to allow closer proximity
            # but still prevent complete overlap
            if 'person' in obs_type:
                cx, cy = shape.center
                obstacle_radius = shape.radius
                distance = np.hypot(x - cx, y - cy)
                # Allow closer distance between people but prevent overlap
                min_distance = self.radius + obstacle_radius * 0.3  # More lenient
                if distance < min_distance:
                    return False
                continue
            
            # Check collision with circle obstacles
            if obs_type == 'circle' or obs_type.startswith('circle-'):
                cx, cy = shape.center
                obstacle_radius = shape.radius
                distance = np.hypot(x - cx, y - cy)
                if distance < (check_radius + obstacle_radius):
                    return False
            
            # Check collision with rectangle obstacles
            elif obs_type == 'rect':
                bbox = shape.get_bbox()
                # Expand rectangle by check_radius and check if point is inside
                if (bbox.xmin - check_radius <= x <= bbox.xmax + check_radius and 
                    bbox.ymin - check_radius <= y <= bbox.ymax + check_radius):
                    # Calculate precise distance to rectangle
                    closest_x = np.clip(x, bbox.xmin, bbox.xmax)
                    closest_y = np.clip(y, bbox.ymin, bbox.ymax)
                    distance = np.hypot(x - closest_x, y - closest_y)
                    if distance < check_radius:
                        return False
        
        return True
    
    def _normalize_position(self):
        """Ensure position stays within boundaries."""
        self.x = np.clip(self.x, self.xlim[0] + self.radius, self.xlim[1] - self.radius)
        self.y = np.clip(self.y, self.ylim[0] + self.radius, self.ylim[1] - self.radius)
    
    @staticmethod
    def _normalize_angle(angle):
        """Normalize angle to [-pi, pi] range."""
        return (angle + np.pi) % (2 * np.pi) - np.pi


# Legacy function for backward compatibility
def normalize_angle(angle):
    """Normalize angle to [-pi, pi] range."""
    return (angle + np.pi) % (2 * np.pi) - np.pi

    
    
    
        
        
