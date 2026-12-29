flowchart TD
    baseline["Verified separately: Gazebo survey reaches perception_pose and sees marker 209; frontend workflows pass with mock data"]

    subgraph monitoring["Milestone 1: Live read-only dashboard"]
        modes["TODO: Separate Mock and Live read-only modes; disable simulation commands in Live"]
        readings["TODO: Subscribe to status light detections; show server, marker, component readings and capture time"]
        camera["TODO: Display the annotated wrist image and match it to the report by capture timestamp"]
        stale["TODO: Show disconnected, stale, unknown and not observed states without reporting healthy"]
        monitorTest["Verify: Start survey from terminal; see marker 209 and matching frame; stop detector and see stale status"]
        modes --> readings --> camera --> monitorTest
        readings --> stale --> monitorTest
    end

    subgraph inspection["Milestone 2: End-to-end status inspection"]
        inspect["TODO: Chain verified rack scene and survey pose to chassis acquisition, 250 mm inspection and alignment check"]
        report["TODO: Return job ID, target, timestamps, post-alignment readings and annotated evidence"]
        inspectTest["Verify: Inject a red Power light in Gazebo and identify it on rack 3 server 2; missing marker or stale evidence yields inconclusive"]
        inspect --> report --> inspectTest
    end

    subgraph hdd["Milestone 3: Coordinated HDD removal in Gazebo"]
        target["TODO: Resolve rack 3 / server 2 / drive 1 to chassis 209, HDD marker 17 and slot_01_bay_1; check active bay"]
        approve["TODO: Bind approval to one removal job and target; allow only one motion job at a time"]
        handoff["TODO: Connect prepress to grasp only after retraction and confirmed EJECTED feedback from the selected bay"]
        finish["TODO: Record grip, extraction, deck release and retreat; COMPLETE requires successful retreat"]
        recovery["TODO: Confirm cancellation at each stage; if drive is held or stop is uncertain, require recovery"]
        hddTest["Verify: Repeat full cycles; test wrong bay, stale feedback, force-limit abort and cancellation while holding"]
        target --> approve --> handoff --> finish --> hddTest
        approve --> recovery --> hddTest
    end

    acceptance["TODO: Document launch order, read-only interfaces, report fields, recovery steps and measured Gazebo test results"]
    baseline --> modes
    baseline --> inspect
    baseline --> target
    monitorTest --> acceptance
    inspectTest --> acceptance
    hddTest --> acceptance

    optional["Optional future scope: Enable dashboard job submission only after explicit authorization; verify approval, duplicate rejection and reconnect without replay"]
    acceptance -.-> optional
