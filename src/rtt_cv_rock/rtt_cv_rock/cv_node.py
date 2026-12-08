from cv_bridge import CvBridge,CvBridgeError
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
import cv2
from ultralytics import YOLO

class CvRockNode(Node):

    def __init__(self):
        super().__init__('CvRockNode')
        self.bridge = CvBridge()
        self.declare_parameter('weights','')
        self.declare_parameter('color_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('imgsz', 640)
        weights=self.get_parameter('weights').value
        color_topic = self.get_parameter('color_topic').value
        self.conf = self.get_parameter('conf').value
        self.imgsz = self.get_parameter('imgsz').value
        if not weights:
            raise RuntimeError("Set the weights parameter: -p weights:=/path/to/best.pt")
        self.model=YOLO(weights)
        self.pub_annotated = self.create_publisher(Image,'~/image_annotated',1)
        #topic_depth = "/camera/camera/aligned_depth_to_color/image_raw"
        self.subscription = self.create_subscription(
            Image,
            color_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

    def image_callback(self, msg):
        
        #self.get_logger().info(f"image encoding {msg.encoding}, size {msg.width}x{msg.height}")
        # ROS image message to OpenCV image (a NumPy array), converted to bgr8 if needed
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().error(f"could not convert the image:{error}")
            return
        result = self.model(
            cv_image, conf=self.conf, imgsz=self.imgsz, verbose=False
        )[0]
        for box in result.boxes:
            x1,y1,x2,y2 = box.xyxy[0].tolist()
            score = float(box.conf)
            label = result.names[int(box.cls)]

        annotated = result.plot()
        out = self.bridge.cv2_to_imgmsg(annotated, encoding=('bgr8'))
        out.header = msg.header
        self.pub_annotated.publish(out)
       

def main(args=None):
    rclpy.init(args=args)

    node = CvRockNode()

    rclpy.spin(node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()



