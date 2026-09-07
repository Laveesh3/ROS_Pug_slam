import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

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
    
    frames = set()
    count = 0
    while reader.has_next() and count < 1000:
        topic, data, timestamp = reader.read_next()
        if topic == '/tf':
            msg = deserialize_message(data, tf_msg_type)
            for transform in msg.transforms:
                frames.add(f"{transform.header.frame_id} -> {transform.child_frame_id}")
            count += 1
            
    print("Found TF transforms:")
    for f in frames:
        print(f)

if __name__ == '__main__':
    main()
