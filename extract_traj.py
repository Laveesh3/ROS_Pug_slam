import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
import numpy as np

def quaternion_matrix(q):
    x, y, z, w = q
    n = np.dot(q, q)
    if n < np.finfo(float).eps:
        return np.identity(4)
    q = q * np.sqrt(2.0 / n)
    q = np.outer(q, q)
    return np.array([
        [1.0-q[1, 1]-q[2, 2],     q[0, 1]-q[2, 3],     q[0, 2]+q[1, 3], 0.0],
        [    q[0, 1]+q[2, 3], 1.0-q[0, 0]-q[2, 2],     q[1, 2]-q[0, 3], 0.0],
        [    q[0, 2]-q[1, 3],     q[1, 2]+q[0, 3], 1.0-q[0, 0]-q[1, 1], 0.0],
        [                0.0,                 0.0,                 0.0, 1.0]])

def translation_matrix(direction):
    M = np.identity(4)
    M[:3, 3] = direction[:3]
    return M

def get_rosbag_options(path):
    storage_options = rosbag2_py.StorageOptions(uri=path, storage_id='mcap')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    return storage_options, converter_options

def main():
    reader = rosbag2_py.SequentialReader()
    storage, converter = get_rosbag_options('pug_eval_data_2')
    reader.open(storage, converter)
    
    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    
    tf_msg_type = get_message(type_map['/tf'])
    gt_msg_type = get_message(type_map['/ground_truth/odom'])
    
    map_to_odom = None
    odom_to_base = None
    
    cartographer_traj = []
    gt_traj = []
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        
        if topic == '/tf':
            msg = deserialize_message(data, tf_msg_type)
            for t in msg.transforms:
                trans = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
                rot = np.array([t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w])
                
                mat = np.dot(translation_matrix(trans), quaternion_matrix(rot))
                
                if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                    map_to_odom = mat
                elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                    odom_to_base = mat
                    
            if map_to_odom is not None and odom_to_base is not None:
                map_to_base = np.dot(map_to_odom, odom_to_base)
                tx, ty, tz = map_to_base[:3, 3]
                m00, m01, m02, m03 = map_to_base[0]
                m10, m11, m12, m13 = map_to_base[1]
                m20, m21, m22, m23 = map_to_base[2]
                tr = m00 + m11 + m22
                if tr > 0:
                    S = np.sqrt(tr+1.0) * 2
                    qw = 0.25 * S
                    qx = (m21 - m12) / S
                    qy = (m02 - m20) / S
                    qz = (m10 - m01) / S
                elif (m00 > m11) and (m00 > m22):
                    S = np.sqrt(1.0 + m00 - m11 - m22) * 2
                    qw = (m21 - m12) / S
                    qx = 0.25 * S
                    qy = (m01 + m10) / S
                    qz = (m02 + m20) / S
                elif m11 > m22:
                    S = np.sqrt(1.0 + m11 - m00 - m22) * 2
                    qw = (m02 - m20) / S
                    qx = (m01 + m10) / S
                    qy = 0.25 * S
                    qz = (m12 + m21) / S
                else:
                    S = np.sqrt(1.0 + m22 - m00 - m11) * 2
                    qw = (m10 - m01) / S
                    qx = (m02 + m20) / S
                    qy = (m12 + m21) / S
                    qz = 0.25 * S
                
                cartographer_traj.append(f"{timestamp/1e9:.6f} {tx} {ty} {tz} {qx} {qy} {qz} {qw}")
                odom_to_base = None 
                
        elif topic == '/ground_truth/odom':
            msg = deserialize_message(data, gt_msg_type)
            tx = msg.pose.pose.position.x
            ty = msg.pose.pose.position.y
            tz = msg.pose.pose.position.z
            qx = msg.pose.pose.orientation.x
            qy = msg.pose.pose.orientation.y
            qz = msg.pose.pose.orientation.z
            qw = msg.pose.pose.orientation.w
            gt_traj.append(f"{timestamp/1e9:.6f} {tx} {ty} {tz} {qx} {qy} {qz} {qw}")

    with open('cartographer.tum', 'w') as f:
        f.write('\n'.join(cartographer_traj))
    with open('groundtruth.tum', 'w') as f:
        f.write('\n'.join(gt_traj))
        
    print(f"Extracted {len(cartographer_traj)} Cartographer poses and {len(gt_traj)} Ground Truth poses.")

if __name__ == '__main__':
    main()
