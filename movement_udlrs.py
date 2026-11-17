from motoron import MotoronI2C
import time

mc = MotoronI2C()

mc.reinitialize()
mc.disable_crc()
mc.clear_reset_flag()

motor_1 = 1
motor_2 = 2

mc.set_max_acceleration(1,800)
mc.set_max_deceleration(1,800)

# Below are the function: Including Forward, Backward, left, right and stop.
# reminder to calculate the max rotation per mode ranging from 0 - 800
def forward(ex1,ex2):# Add something in this, so i could measure the amount of speed it need to go.
    mc.set_speed(motor_1,int(ex1))
    mc.set_speed(motor_2,int(ex2))
def backward(ex1,ex2):
    mc.set_speed(motor_1,-int(ex1))
    mc.set_speed(motor_2,-int(ex2))
def left():
    mc.set_speed(motor_1,-300)
    mc.set_speed(motor_2,300)
def right():
    mc.set_speed(motor_1,300)
    mc.set_speed(motor_2,-300)
def stop():
    mc.set_speed(motor_1,0)
    mc.set_speed(motor_2,0)
    


    
