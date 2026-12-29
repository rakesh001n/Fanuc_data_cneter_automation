# TODO 1 — Application setup. Write FastAPI and ROS client lifecycle code here.
# Serve index.html and app.js. Connect to the running coordinator; starting
# the web server must not launch a second robot stack or move the arm.






# TODO 2 — Prompt parsing. Write the parser and request validation here.
# Translate inspection/removal text to an operation, rack, server, and optional
# drive. Ask for missing details; never execute prompt text as a shell command.






# TODO 3 — Job API. Write submit, snapshot, approve, and cancel endpoints here.
# Return a job ID; deduplicate repeat submissions. Forward the exact job and
# target for approval. Only the coordinator decides whether motion can proceed.






# TODO 4 — Live updates. Write the WebSocket and camera handlers here.
# Emit job ID, stage, target, timestamp, and failure reason. Bridge the relevant
# annotated camera feed. Send current state when a client reconnects.






# End of backend work area.
