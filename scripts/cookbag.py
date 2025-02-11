#!/usr/bin/env python3
# Taken from http://wiki.ros.org/rosbag/Cookbook

"""
@file   cookbag.py
@brief  Script to reorganize a ROS 2 bag file by message timestamps.
@author Russell Buchanan
"""

import argparse
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialWriter, StorageOptions, ConverterOptions
from rosidl_runtime_py.utilities import get_message
import rclpy
from rclpy.time import Time
from rclpy.clock import ClockType

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=str, required=True)
    parser.add_argument("--output", type=str, required=True)
    args = parser.parse_args()

    # Initialize ROS 2
    rclpy.init()

    # Set up the writer for the output bag
    storage_options = StorageOptions(uri=args.output, storage_id='sqlite3')
    converter_options = ConverterOptions('', '')
    writer = SequentialWriter()
    writer.open(storage_options, converter_options)

    # Read the input bag
    from rosbag2_py import SequentialReader
    reader = SequentialReader()
    reader.open(StorageOptions(uri=args.input, storage_id='sqlite3'), ConverterOptions('', ''))

    # Get the topic metadata
    topic_types = reader.get_all_topics_and_types()

    # Create a map of topic names to message types
    topic_type_map = {topic.name: topic.type for topic in topic_types}

    # Write the topics to the output bag
    for topic in topic_types:
        writer.create_topic(topic)

    # Process messages
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg_type = get_message(topic_type_map[topic])
        msg = deserialize_message(data, msg_type)

        # Handle /tf messages specifically
        if topic == "/tf" and hasattr(msg, 'transforms') and msg.transforms:
            timestamp = msg.transforms[0].header.stamp
        elif hasattr(msg, 'header') and hasattr(msg.header, 'stamp'):
            timestamp = msg.header.stamp
        else:
            timestamp = Time(nanoseconds=t).to_msg()

        # Convert the timestamp to nanoseconds (integer)
        timestamp_ns = timestamp.sec * 1_000_000_000 + timestamp.nanosec

        # Write the message to the output bag
        writer.write(topic, data, timestamp_ns)

    # Clean up
    writer.close()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
    print("Bag processing complete. Exiting.")