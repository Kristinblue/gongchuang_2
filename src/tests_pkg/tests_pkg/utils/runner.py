"""测试节点共用的运行入口。"""

import rclpy


def run_node(node_class):
    """初始化、运行并收尾一个测试节点。

    Args:
        node_class: 继承 rclpy.node.Node 的节点类，无参构造。
    """
    rclpy.init()
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            # 测试节点实现了 close() 就在收尾时调用，让车先停下来再销毁节点。
            close = getattr(node, 'close', None)
            if close is not None:
                try:
                    close()
                except Exception:
                    pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
