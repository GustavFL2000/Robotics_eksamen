from controller import Supervisor
import math

# Constants for wheel and robot dimensions
WHEEL_RADIUS = 0.02
WHEEL_DISTANCE = 0.052

# Initial position
INITIAL_X = 0.375
INITIAL_Y = -0.875

# Goal Seeking distances (meters)
GOAL_SEEKING_DISTANCE = 0.30
STOP_DISTANCE = 0.10


def get_robot_position(left_encoder, right_encoder):
    left_distance = left_encoder.getValue() * WHEEL_RADIUS
    right_distance = right_encoder.getValue() * WHEEL_RADIUS

    distance = (left_distance + right_distance) / 2.0
    theta = (right_distance - left_distance) / WHEEL_DISTANCE

    delta_x = distance * math.cos(theta)
    delta_y = distance * math.sin(theta)

    return delta_x, delta_y


def get_distance(robot_position, box_position):
    x1 = robot_position[0]
    y1 = robot_position[1]

    x2 = box_position[0]
    y2 = box_position[1]

    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)


def get_angle_to_box(robot_node, robot_position, box_position):
    dx = box_position[0] - robot_position[0]
    dy = box_position[1] - robot_position[1]

    # Vinklen til boksen
    target_angle = math.atan2(dy, dx)

    # Robottens nuværende retning
    orientation = robot_node.getOrientation()
    robot_angle = math.atan2(orientation[3], orientation[0])

    # Beregn vinkelforskellen
    angle_error = target_angle - robot_angle

    # Normaliser vinklen mellem -pi og pi
    angle_error = math.atan2(
        math.sin(angle_error),
        math.cos(angle_error)
    )

    return angle_error


def run_robot(robot):
    timestep = int(robot.getBasicTimeStep())
    max_speed = 6.28

    # Initialiser motorer
    left_motor = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")

    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))

    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    # Initialiser wheel encoders
    left_encoder = robot.getDevice("left wheel sensor")
    right_encoder = robot.getDevice("right wheel sensor")

    left_encoder.enable(timestep)
    right_encoder.enable(timestep)

    # Find robotten og boksen
    robot_node = robot.getSelf()
    box = robot.getFromDef("BOX")

    if box is None:
        print("FEJL: Boksen blev ikke fundet.")
        return

    # Initialiser proximity sensors
    prox_sensors = []

    for ind in range(8):
        sensor_name = "ps" + str(ind)
        sensor = robot.getDevice(sensor_name)
        sensor.enable(timestep)
        prox_sensors.append(sensor)

    while robot.step(timestep) != -1:

        # Beregn estimeret position med wheel encoders
        delta_x, delta_y = get_robot_position(
            left_encoder, right_encoder
        )

        current_x = INITIAL_X + delta_x
        current_y = INITIAL_Y + delta_y

        print(f"Estimated Position: ({current_x:.3f}, {current_y:.3f})")

        # Hent faktiske positioner
        robot_position = robot_node.getPosition()
        box_position = box.getPosition()

        # Beregn afstand til boksen
        distance = get_distance(robot_position, box_position)

        print(f"Distance to box: {distance:.3f} m")

        # Stop når målet er nået
        if distance < STOP_DISTANCE:
            left_motor.setVelocity(0.0)
            right_motor.setVelocity(0.0)

            print("Målet er nået!")
            break

        # Registrer vægge
        left_wall = prox_sensors[5].getValue() > 80
        front_wall = prox_sensors[7].getValue() > 80

        left_speed = max_speed
        right_speed = max_speed

        # -------------------------
        # GOAL SEEKING
        # -------------------------
        if distance < GOAL_SEEKING_DISTANCE:

            angle_error = get_angle_to_box(
                robot_node,
                robot_position,
                box_position
            )

            if angle_error > 0.1:
                print("Goal Seeking: Turn left")

                left_speed = -max_speed / 3
                right_speed = max_speed / 3

            elif angle_error < -0.1:
                print("Goal Seeking: Turn right")

                left_speed = max_speed / 3
                right_speed = -max_speed / 3

            else:
                print("Goal Seeking: Drive towards box")

                left_speed = max_speed / 2
                right_speed = max_speed / 2

        # -------------------------
        # WALL FOLLOWING
        # -------------------------
        elif front_wall:
            print("Wall Following: Turn right")

            left_speed = max_speed
            right_speed = -max_speed

        elif left_wall:
            print("Wall Following: Drive forward")

            left_speed = max_speed
            right_speed = max_speed

        else:
            print("Wall Following: Turn left")

            left_speed = max_speed / 8
            right_speed = max_speed

        # Opdater motorernes hastighed
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)


if __name__ == "__main__":
    my_robot = Supervisor()
    run_robot(my_robot)