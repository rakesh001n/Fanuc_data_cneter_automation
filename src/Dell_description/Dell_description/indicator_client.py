"""Starter for the user-written ROS 2 fault indicator client."""

import rclpy
from datacenter_fault_interfaces.srv import ResetIndicator, SetIndicator
import argparse



def main():
    """Send a set or reset request and report its result."""

    # TODO: Parse server_id and indicator_id. Accept --rgb R G B, --state
    # healthy/warning/fault from config/fault_indicators.yaml, or --reset.
    parser = argparse.ArgumentParser(description='Send a set or reset request to the fault indicator server.')
    parser.add_argument('server_id', help='Server ID')
    parser.add_argument('indicator_id', help='Indicator ID')
    parser.add_argument('--rgb', nargs=3, type=float, help='RGB values for SetIndicator (normalized 0-1)')
    parser.add_argument('--state', choices=['healthy', 'warning', 'fault'], help='State for SetIndicator')
    parser.add_argument('--reset', action='store_true', help='Send a ResetIndicator request')
    args = parser.parse_args() 
    request = SetIndicator.Request()  # or ResetIndicator.Request()
    request.server_id = args.server_id
    request.indicator_id = args.indicator_id
    request.color.r = 1.0
    request.color.g = 0.0
    request.color.b = 0.0
    request.color.a = 1.0 # Fully opaque    
    print(request)
    # TODO: Initialize rclpy and create a node. For set, construct
    # datacenter_fault_interfaces.srv.SetIndicator.Request with a
    # std_msgs.msg.ColorRGBA (normalized RGB and alpha 1.0).

    # TODO: For reset, construct ResetIndicator.Request with the two IDs.
    # TODO: Create a client for /fault_sim/set_indicator or
    # /fault_sim/reset_indicator and use wait_for_service with a timeout.
    # TODO: Send with call_async and wait for the future with a timeout.
    # TODO: Report response.message, return nonzero on failure, and shut
    # down the node and rclpy in a finally block.
    rclpy.init(args=[])
    node = rclpy.create_node('indicator_client')
    client = node.create_client(
    SetIndicator,
    "/fault_sim/set_indicator",
    )
    try:
        available = client.wait_for_service(timeout_sec=5.0)
        if available:
            print("Service is available, sending request...")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if future.done():
                response = future.result()
                if response.message:
                    print("Indicator set successfully.")
                else:
                    print(f"Failed to set indicator: {response.message}")
                print(f"Response: {response.message}")
            else:
                print("Service call did not complete within the timeout.")
        else:
            print("Service not available after waiting 5 seconds.")
    except Exception as e:
        print(f"Service call failed: {e}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()



if __name__ == '__main__':
    main()