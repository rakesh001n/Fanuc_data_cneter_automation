# TODO 1: Find the marker ID for a requested server. Start here; no robot needed.
# Input: a server name such as "rack_3_server_2".
# Read the "markers" table in Dell_description/config/chassis_markers.json.
# Return the ID from that table. If the name is unknown, report an error.
# Check: "rack_3_server_2" should return 209; "rack_3_server_9" should fail.
# Write your lookup function below.

import json

def get_chassis_marker_id(server_name):
    file_path = "src/Dell_description/config/chassis_markers.json"
    with open(file_path, "r") as file:
        data = json.load(file)
        marker = data["markers"]
        print(marker)





# TODO 2: Inspect one server and return its light readings.
# Use TODO 1 to find the expected chassis marker. Use maintenance_coordinator.py
# to reach perception_pose and find that marker, then use status_inspection.py
# to align the wrist camera at 250 mm. Record the ROS time AFTER alignment.
# On /status_lights/detections, wait for a report for that server and marker
# whose capture stamp is newer than the recorded time. Give the wait a timeout.
# Return the job ID, server, capture stamp and readings. Red means a fault was
# observed; an unclear color is "unknown"; a missing light is "not observed".
# Check: an old green frame followed by a fresh red Power frame must report
# the Power fault. If no fresh matching report arrives, return "inconclusive".
# Write your inspection function below.






# TODO 3: Confirm which drive to remove, then press its release button.
# Input: job ID, rack, server and front-panel drive number. Use button_markers.py
# marker_id(rack, server - 1, drive) to find the HDD marker used as the bay ID.
# Example: rack 3, server 2, drive 1 -> chassis 209, HDD 17, slot_01_bay_1.
# Check that this is the bay configured in Gazebo. Ask the operator to approve
# this exact job and drive. If the bay differs or approval is denied, do not press.
# Reuse prepress.py with its contact and clearance checks. Allow TODO 4 to start
# only after the tool has retracted AND this bay reports EJECTED.
# Write your approval and ejection function below.






# TODO 4: Move the ejected drive onto the AMR deck.
# Use grasp.py with the same bay ID approved in TODO 3. Report progress from
# the robot's feedback: GRASPED, EXTRACTED, then PLACED when the drive is released.
# Check: if the drive is on the deck but the arm has not retreated, the job is
# not COMPLETE. If the dashboard reconnects, show progress; do not repeat the grasp.
# Write your extraction and placement function below.






# TODO 5: Handle cancellation or failure without dropping a held drive.
# Stop the current stage, wait for confirmation that motion stopped, and record
# the job ID, stage and reason. Do not start the next stage or retry the press.
# Check: if cancelled while GRASPED, keep the gripper closed and return
# RECOVERY REQUIRED. Also use that result if you cannot confirm the stop.
# Do not automatically reset the bay or start another job during recovery.
# Write your cancellation and recovery function below.






# End of job work area.
