
"""my_obstacle avoidance controller."""
"""use with the world obstacle_avoidance.wbt"""

from controller import Supervisor
import math

TIME_STEP = 64
MAX_SPEED = 6.28
NORMAL_HASTIGHED = 0.9 * MAX_SPEED

timestep_taeller = 0
gammel_afstand = float('inf')
nuværende_tilstand = "KØR_FREM"

robot = Supervisor()

# Initialiser afstandssensorer
ps = []
psNames = [
    'ps0', 'ps1', 'ps2', 'ps3',
    'ps4', 'ps5', 'ps6', 'ps7'
]

for name in psNames:
    sensor = robot.getDevice(name)
    sensor.enable(TIME_STEP)
    ps.append(sensor)

# Initialiser motorer
leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# Initialiser GPS
gps = robot.getDevice("gps")
gps.enable(TIME_STEP)

# Initialiser kompas
compass = robot.getDevice("compass")
compass.enable(TIME_STEP)

# Find bolden i Webots-verdenen
ball = robot.getFromDef("BALL")

if ball is None:
    print("FEJL: Bolden blev ikke fundet. Kontrollér DEF BALL i verdenen.")
    robot.simulationQuit(1)

ball_translation = ball.getField("translation")


def get_distance(robot_gps_values, ball_gps_values):
    x1 = robot_gps_values[0]
    y1 = robot_gps_values[1]

    x2 = ball_gps_values[0]
    y2 = ball_gps_values[1]

    distance = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

    return distance


print("Controller startet")

# Hovedloop
while robot.step(TIME_STEP) != -1:

    # Læs afstandssensorer
    psValues = []
    for sensor in ps:
        psValues.append(sensor.getValue())

    # Registrer forhindringer
    right_obstacle = psValues[1] > 80.0 or psValues[2] > 80.0
    left_obstacle = psValues[5] > 80.0 or psValues[6] > 80.0
    straight_ahead_obstacle = psValues[7] > 80.0 or psValues[0] > 80.0

    if right_obstacle:
        print("Der er noget til højre")

    if left_obstacle:
        print("Der er noget til venstre")

    if straight_ahead_obstacle:
        print("Der er noget lige fremme")

    # Hent positioner og beregn afstand
    gps_values = gps.getValues()
    ball_gps_values = ball_translation.getSFVec3f()

    distance = get_distance(gps_values, ball_gps_values)

    print(f"Afstand til bolden: {distance:.2f} meter")

    # Stop, når robotten når målet
    if distance < 0.10:
        leftMotor.setVelocity(0.0)
        rightMotor.setVelocity(0.0)
        print("Målet er nået!")
        break

    # Standardhastigheder
    leftSpeed = NORMAL_HASTIGHED
    rightSpeed = NORMAL_HASTIGHED

    # Tilstand: Kør frem
    if nuværende_tilstand == "KØR_FREM":

        leftSpeed = NORMAL_HASTIGHED
        rightSpeed = NORMAL_HASTIGHED

        timestep_taeller += 1

        # Evaluer efter 10 timesteps
        if timestep_taeller >= 5:

            if distance < gammel_afstand:
                print("Afstanden er blevet mindre. Fortsætter fremad!")

                gammel_afstand = distance
                timestep_taeller = 0

            else:
                print("Afstanden blev ikke mindre. Skifter retning!")

                nuværende_tilstand = "SKIFT_RETNING"
                timestep_taeller = 0

    # Tilstand: Skift retning
    elif nuværende_tilstand == "SKIFT_RETNING":

        leftSpeed = NORMAL_HASTIGHED
        rightSpeed = -NORMAL_HASTIGHED

        timestep_taeller += 1

        # Drej i 10 timesteps
        if timestep_taeller >= 5:
            nuværende_tilstand = "KØR_FREM"
            gammel_afstand = distance
            timestep_taeller = 0

    # Undgå forhindringer
    if left_obstacle:
        leftSpeed = NORMAL_HASTIGHED
        rightSpeed = -NORMAL_HASTIGHED

    elif right_obstacle:
        leftSpeed = -NORMAL_HASTIGHED
        rightSpeed = NORMAL_HASTIGHED

    # Sæt motorhastigheder
    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)
