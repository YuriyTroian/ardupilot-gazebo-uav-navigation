"""Спільний запуск вузла з коректним завершенням (NFR-4)."""
import rclpy
from rclpy.executors import ExternalShutdownException


def run_node(node_factory, on_exit=None):
    """Створює вузол, виконує spin і гарантує звільнення ресурсів.

    Помилки, що виникають лише через вимкнення контексту rclpy під час зупинки
    launch-файла, не вважаються збоєм вузла.
    """
    rclpy.init()
    node = node_factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if on_exit is not None:
            on_exit(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
