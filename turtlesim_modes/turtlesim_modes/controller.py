"""Controlador de tres modos de operacion para turtlesim."""

import time
import math
import threading
from enum import IntEnum

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from turtlesim_msgs.msg import Pose

from turtlesim_mode_interfaces.action import FollowTrajectory
from turtlesim_mode_interfaces.srv import SetMode


class Mode(IntEnum):
    """Codigos usados por el servicio SetMode."""

    MANUAL = 0
    CIRCLE = 1
    TRAJECTORY = 2


def clamp(value, lower, upper):
    """Limita un valor al intervalo [lower, upper]."""
    return max(lower, min(value, upper))


def normalize_angle(angle):
    """Normaliza un angulo al intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class TurtlesimModeController(Node):
    """Selecciona modos y controla la tortuga mediante servicios y acciones."""

    def __init__(self):
        super().__init__('turtlesim_mode_controller')

        self._group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._mode = Mode.MANUAL
        self._clockwise = False
        self._pose = None
        self._trajectory_active = False

        self._velocity_publisher = self.create_publisher(
            Twist, '/turtle1/cmd_vel', 10)
        self._mode_publisher = self.create_publisher(
            String, '/current_mode', 10)
        self._pose_subscription = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self._pose_callback,
            10,
            callback_group=self._group,
        )

        self._mode_service = self.create_service(
            SetMode,
            '/set_mode',
            self._set_mode_callback,
            callback_group=self._group,
        )

        self._trajectory_server = ActionServer(
            self,
            FollowTrajectory,
            '/follow_trajectory',
            execute_callback=self._execute_trajectory,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._group,
        )

        self._circle_timer = self.create_timer(
            0.05, self._circle_control, callback_group=self._group)
        self._mode_timer = self.create_timer(
            1.0, self._publish_mode, callback_group=self._group)

        self.get_logger().info(
            'Controlador listo. Modo inicial: MANUAL.')
        self._publish_mode()

    def _pose_callback(self, msg):
        self._pose = msg

    def _set_mode_callback(self, request, response):
        try:
            requested_mode = Mode(request.mode)
        except ValueError:
            response.success = False
            response.message = 'Modo invalido. Use 0, 1 o 2.'
            response.active_mode = int(self._mode)
            return response

        with self._state_lock:
            self._mode = requested_mode
            self._clockwise = request.clockwise

        # Se envia un solo cero al cambiar de estado. En manual no se siguen
        # publicando ceros, pues eso competiria con teleop o RQT.
        self._stop_once()
        self._publish_mode()

        if requested_mode == Mode.MANUAL:
            response.message = (
                'Modo MANUAL activo. Use teleop o RQT para mover la tortuga.')
        elif requested_mode == Mode.CIRCLE:
            direction = 'horario' if request.clockwise else 'antihorario'
            response.message = f'Modo CIRCULOS activo, sentido {direction}.'
        else:
            response.message = (
                'Modo TRAYECTORIA seleccionado. Envie una meta a '
                '/follow_trajectory.')

        response.success = True
        response.active_mode = int(requested_mode)
        self.get_logger().info(response.message)
        return response

    def _goal_callback(self, goal_request):
        if self._pose is None:
            self.get_logger().warning(
                'Meta rechazada: aun no se recibe /turtle1/pose.')
            return GoalResponse.REJECT

        coordinates = list(goal_request.x) + list(goal_request.y)
        if any(value < 0.5 or value > 10.5 for value in coordinates):
            self.get_logger().warning(
                'Meta rechazada: use coordenadas entre 0.5 y 10.5.')
            return GoalResponse.REJECT

        with self._state_lock:
            if self._trajectory_active:
                self.get_logger().warning(
                    'Meta rechazada: ya existe una trayectoria activa.')
                return GoalResponse.REJECT
            self._trajectory_active = True

        self.get_logger().info('Meta de trayectoria aceptada.')
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        self.get_logger().info('Solicitud de cancelacion recibida.')
        return CancelResponse.ACCEPT

    def _execute_trajectory(self, goal_handle):
        result = FollowTrajectory.Result()

        with self._state_lock:
            self._mode = Mode.TRAJECTORY
        self._publish_mode()

        try:
            points = zip(goal_handle.request.x, goal_handle.request.y)

            for point_number, (target_x, target_y) in enumerate(points, 1):
                while rclpy.ok():
                    if goal_handle.is_cancel_requested:
                        self._stop_once()
                        self._set_manual_state()
                        goal_handle.canceled()
                        result.completed = False
                        result.message = 'Trayectoria cancelada por el usuario.'
                        self.get_logger().info(result.message)
                        return result

                    if self._mode != Mode.TRAJECTORY:
                        self._stop_once()
                        goal_handle.abort()
                        result.completed = False
                        result.message = (
                            'Trayectoria interrumpida por cambio de modo.')
                        self.get_logger().warning(result.message)
                        return result

                    pose = self._pose
                    if pose is None:
                        time.sleep(0.05)
                        continue

                    dx = float(target_x) - pose.x
                    dy = float(target_y) - pose.y
                    distance = math.hypot(dx, dy)

                    feedback = FollowTrajectory.Feedback()
                    feedback.current_point = point_number
                    feedback.distance_remaining = float(distance)
                    goal_handle.publish_feedback(feedback)

                    if distance < 0.15:
                        self._stop_once()
                        self.get_logger().info(
                            f'Punto {point_number}/3 alcanzado: '
                            f'({target_x:.2f}, {target_y:.2f}).')
                        time.sleep(0.20)
                        break

                    desired_heading = math.atan2(dy, dx)
                    heading_error = normalize_angle(
                        desired_heading - pose.theta)

                    command = Twist()
                    command.angular.z = clamp(
                        4.0 * heading_error, -2.5, 2.5)

                    # Primero orienta la tortuga y luego avanza. La reduccion
                    # cerca del punto evita oscilaciones y sobrepasos grandes.
                    if abs(heading_error) < 1.0:
                        alignment = max(
                            0.0, 1.0 - abs(heading_error) / 1.0)
                        command.linear.x = min(
                            2.0, 1.5 * distance) * alignment

                    self._velocity_publisher.publish(command)
                    time.sleep(0.05)

            self._stop_once()
            self._set_manual_state()
            goal_handle.succeed()
            result.completed = True
            result.message = (
                'Trayectoria completada. Retorno automatico a MANUAL.')
            self.get_logger().info(result.message)
            return result
        finally:
            with self._state_lock:
                self._trajectory_active = False

    def _circle_control(self):
        if self._mode != Mode.CIRCLE:
            return

        command = Twist()
        command.linear.x = 1.5
        command.angular.z = -1.5 if self._clockwise else 1.5
        self._velocity_publisher.publish(command)

    def _set_manual_state(self):
        with self._state_lock:
            self._mode = Mode.MANUAL
        self._publish_mode()

    def _stop_once(self):
        self._velocity_publisher.publish(Twist())

    def _mode_text(self):
        if self._mode == Mode.MANUAL:
            return 'MANUAL'
        if self._mode == Mode.CIRCLE:
            direction = 'HORARIO' if self._clockwise else 'ANTIHORARIO'
            return f'AUTONOMO_CIRCULOS_{direction}'
        state = 'ACTIVA' if self._trajectory_active else 'EN_ESPERA'
        return f'AUTONOMO_TRAYECTORIA_{state}'

    def _publish_mode(self):
        msg = String()
        msg.data = self._mode_text()
        self._mode_publisher.publish(msg)

    def destroy_node(self):
        self._trajectory_server.destroy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TurtlesimModeController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_once()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

