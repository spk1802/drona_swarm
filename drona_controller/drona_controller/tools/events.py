from std_msgs.msg import String


class EventPub:
    def __init__(self, node, topic, depth=50):
        self.pub = node.create_publisher(String, topic, depth)

    def __call__(self, event, detail=''):
        try:
            self.pub.publish(String(data=f'{event}|{detail}'))
        except Exception:
            pass
