import pygame
import sys
import math

"""
github project
A 3-DOF point mass kinematic model of an ideal proportional navigation guidance missile
https://github.com/gedeschaines/propNav
- written entirely in Python 3; dependent upon only two readily available modules
    - NumPy and Matplotlib

"""

# Initialize Pygame
pygame.init()

# --- Game Constants and Setup ---

# Define screen dimensions
SCREEN_WIDTH = 1280
SCREEN_HEIGHT = 720

# Define colors using RGB tuples
BLACK = (0, 0, 0)
BLUE = (0, 0, 255)
WHITE = (255, 255, 255)

# Set up the display window and title
screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
pygame.display.set_caption("Triangle Missile Game")

# Create a clock object to control the game's frame rate
clock = pygame.time.Clock()

# --- Missile Class Definition ---


class Missile:
    """
    Represents the player's missile as a triangle on the screen.
    This class encapsulates all the properties and behaviors of the missile.
    """

    def __init__(self, x, y, width, height, speed):
        """
        Initializes the missile with its position, width, height, and speed.

        Args:
            x (int): The initial x-coordinate of the missile's center.
            y (int): The initial y-coordinate of the missile's center.
            width (int): The width of the missile's base.
            height (int): The height of the missile from base to tip.
            speed (int): The movement speed in pixels per frame.
        """

        self.x = x
        self.y = y
        self.width = width
        self.height = height
        self.speed = speed

        # New attribute for rotation angle, in degrees
        self.angle = 0
        self.rotation_speed = 3  # Degrees per frame

    def draw(self, screen):
        """
        Draws the missile as a blue, stylized missile shape on the screen.
        The missile is rotated based on the missile's current angle.

        Args:
            screen (pygame.Surface): The surface to draw the missile on.
        """
        # Create a surface for the missile's un-rotated image
        missile_surface = pygame.Surface(
            (self.width, self.height), pygame.SRCALPHA)
        missile_surface.fill((0, 0, 0, 0))  # Make surface transparent

        # Define the points for a simple triangle shape
        triangle_points = [
            (self.width // 2, 0),                       # Top point
            (0, self.height),                           # Bottom-left point
            (self.width, self.height)                   # Bottom-right point
        ]

        # Draw the triangle (missile) onto the temporary surface
        pygame.draw.polygon(missile_surface, BLUE, triangle_points)

        # missile_surface = pygame.transform.scale(missile_surface, (5,5))
        # Rotate the surface
        rotated_surface = pygame.transform.rotate(missile_surface, self.angle)

        # Get the rectangle for the rotated surface and center it at the missile's position
        rotated_rect = rotated_surface.get_rect(center=(self.x, self.y))

        # Blit (draw) the rotated surface onto the main screen
        screen.blit(rotated_surface, rotated_rect)

    def update(self, keys, screen_width, screen_height):
        """
        Updates the missile's position and rotation based on keyboard input
        and keeps it within the screen boundaries.

        Args:
            keys (list): The list of pressed keys from pygame.key.get_pressed().
            screen_width (int): The width of the screen.
            screen_height (int): The height of the screen.
        """
        # Update the missile's rotation based on 'A' and 'D' key presses
        if keys[pygame.K_a]:
            self.angle += self.rotation_speed
        if keys[pygame.K_d]:
            self.angle -= self.rotation_speed

        # Wrap the angle to keep it between 0 and 360
        self.angle %= 360

        # Update the missile's position based on 'W' key press (forward movement)
        if keys[pygame.K_w]:
            # Convert angle to radians for trigonometric functions
            angle_rad = math.radians(self.angle)
            # Calculate new position based on current angle and speed
            # Use negative sine and cosine for correct direction in Pygame
            self.x -= self.speed * math.sin(angle_rad)
            self.y -= self.speed * math.cos(angle_rad)

        # Clamp the missile's position to keep it within the screen boundaries
        if self.x < 0:
            self.x = 0
        if self.x > screen_width:
            self.x = screen_width
        if self.y < 0:
            self.y = 0
        if self.y > screen_height:
            self.y = screen_height

# --- Main Game Loop ---


# Create an instance of the Missile class with a width and height
scale = 0.3

missile = Missile(
    x=SCREEN_WIDTH // 2,
    y=SCREEN_HEIGHT // 2,
    width=30 * scale,
    height=40 * scale,
    speed=5
)

# A flag to control the game loop
running = True

while running:
    # Event handling loop
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    # Get the state of all keyboard keys
    keys = pygame.key.get_pressed()

    # Update the missile's state by calling its update method
    missile.update(keys, SCREEN_WIDTH, SCREEN_HEIGHT)

    # --- Drawing ---

    # Fill the entire screen with the background color (black)
    screen.fill(BLACK)

    # Draw the missile by calling its draw method
    missile.draw(screen)

    # Update the display to show the changes made in this frame
    pygame.display.flip()

    # --- Frame Rate Control ---

    # This limits the game to a maximum of 60 frames per second
    clock.tick(60)

# --- Exiting the Game ---

# Uninitialize Pygame and exit the system
pygame.quit()
sys.exit()
