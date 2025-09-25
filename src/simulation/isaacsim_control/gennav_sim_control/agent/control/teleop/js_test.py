import pygame

import os
# Set the SDL_JOYSTICK_DEVICE environment variable
# required in docker container environment
os.environ["SDL_JOYSTICK_DEVICE"] = "/dev/input/js1"

pygame.init()
pygame.joystick.init()

joystick_count = pygame.joystick.get_count()
if joystick_count == 0:
    print("No joystick detected.")
else:
    joystick = pygame.joystick.Joystick(0)
    joystick.init()
    print(f"Joystick detected: {joystick.get_name()}")

    while True:
        pygame.event.pump()
        axes = joystick.get_numaxes()
        for i in range(axes):
            axis_value = joystick.get_axis(i)
            print(f"Axis {i} value: {axis_value}")

