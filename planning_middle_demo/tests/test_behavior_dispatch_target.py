import unittest

from contracts_v2 import Job, PROTOCOL_V2
from coordinator_v2 import CoordinatorV2
from planner_v2 import Assignment, Plan


class BehaviorDispatchTargetTests(unittest.TestCase):
    def test_behavior_command_carries_the_platform_subtask_target(self):
        core = CoordinatorV2(
            dict(
                protocol=PROTOCOL_V2,
                objective="makespan",
                platforms=[dict(robot_no=20, pos=[0.0, 0.0])],
                jobs=[],
            ),
            run_id="behavior-target",
            motion="real",
            behavior=True,
        )
        job = Job(
            job_id="A",
            jtype="assault",
            pos=(40.0, 0.0),
            work=60.0,
            window=(0, 100),
            crew=1,
            need_payload=0.0,
            need_sensor=None,
            behavior={"_workbench_task": True},
        )
        job._interop_roles = {"rover_20": "assault"}
        job._interop_paths = {
            "rover_20": [[0.0, 0.0], [0.0, 6.0], [12.0, 8.0]]
        }
        job._interop_subtasks = {
            "rover_20": {
                "subtask_id": "A-S1",
                "task_type": "T-ASL",
                "role": "assault",
                "target": {"point": [12.0, 8.0]},
                "start_s": 0.0,
                "end_s": 20.0,
                "duration_s": 20.0,
                "window_end_s": 100.0,
                "planned_path": [[0.0, 0.0], [0.0, 6.0],
                                 [12.0, 8.0]],
            }
        }
        core.jobs[job.job_id] = job
        core.plan = Plan(
            plan_id=0,
            created_at=0,
            horizon=100,
            objective="timeliness",
            rule_version="test",
            assignments=[
                Assignment(
                    job_id="A",
                    pids=["rover_20"],
                    start=0,
                    end=20,
                    dur=20,
                    seq=0,
                )
            ],
        )

        commands = core._dispatch(0)

        self.assertEqual(len(commands), 1)
        self.assertEqual(commands[0].task["subtask_id"], "A-S1")
        self.assertEqual(commands[0].task["role"], "assault")
        self.assertEqual(commands[0].task["subtask_target"], [12.0, 8.0])
        self.assertEqual(
            commands[0].task["planned_path"],
            [[0.0, 0.0], [0.0, 6.0], [12.0, 8.0]],
        )


if __name__ == "__main__":
    unittest.main()
