
from controller import Robot

robot = Robot()

TIME_STEP = 64
MAX_SPEED = 6.28

# Initialiser motorer
leftMotor = robot.getDevice("left wheel motor")
rightMotor = robot.getDevice("right wheel motor")

leftMotor.setPosition(float("inf"))
rightMotor.setPosition(float("inf"))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)


def drive(left_speed, right_speed, seconds):
    steps = int(seconds * 1000 / TIME_STEP)

    for i in range(steps):
        leftMotor.setVelocity(left_speed)
        rightMotor.setVelocity(right_speed)

        if robot.step(TIME_STEP) == -1:
            return


print("Starter sekvens")

# 1. kør frem i 2 sekunder
print("Kører frem")
drive(MAX_SPEED, MAX_SPEED, 2)

# 2.Drej til venstre i 1 sekund
print("Drejer til venstre")
drive(-MAX_SPEED, MAX_SPEED, 1)

# 3.Kør frem i 2 sekunder
print("Kører frem")
drive(MAX_SPEED, MAX_SPEED, 2)

# 4.Stop robotten
print("Stopper")
leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

#Holde robotten stoppet
while robot.step(TIME_STEP) != -1:
    pass
