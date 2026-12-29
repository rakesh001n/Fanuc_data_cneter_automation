# TODO 1 — Target resolution. Write request types and resolver here.
# Use chassis_markers.json and Dell_description.button_markers.marker_id.
# Distinguish the human drive number from bay_id; for removal require the bay
# configured by the active Gazebo scene. Reject missing or ambiguous targets.






# TODO 2 — Inspect status. Write the inspection workflow here.
# After acquisition, reuse StatusInspection's standoff motion and alignment
# checks. Return a fresh post-alignment report for the requested chassis with
# image timestamp. Distinguish unhealthy, unknown, and not observed.






# TODO 3 — Approve and eject. Write the first removal stage here.
# Bind approval to job ID and resolved drive. Adapt prepress.py's terminal
# confirmation to this approval; keep its fresh contact and clearance gates.
# Confirm retraction and the selected bay's EJECTED state before grasping.






# TODO 4 — Extract and place. Write the second removal stage here.
# Reuse grasp.py; publish its observed progress. PLACED confirms release;
# COMPLETE confirms retreat. Never restart grasp automatically on reconnect.






# TODO 5 — Failure handling. Write stage-specific cancel/recovery handling here.
# If a stop is unconfirmed or a drive is held, report recovery required.
# Do not open the gripper or reset the bay just because the job ended.






# End of job work area.
