"""The sim kit: what a robot simulation of a harness design is built from (MuJoCo). The harness's own sims (ROCKET,
MONOCOPTER, BALANCE) and a project's or user's own robot sims build on it.

    cad_bench.export_mjcf   the CAD program as MJCF (python -m cad_bench.export_mjcf prog.py out/ --free --check)
    sim.scene               dress the export: floors (grid / asphalt / studio / plaza), sun and sky, painted lines,
                            obstacles (CAD scene props or plain boxes / cylinders, weathered so cameras can track
                            them), body-mounted cameras
    sim.props               a project's CAD scene props (cones, drums, barriers, a charging dock ...: harness programs
                            kept with the project, found by path or add_scene_dir) as meshes, colours and height
                            fields for MuJoCo (load_prop)
    sim.sensors             simulated sensors: StereoRig (body cameras rendered to grey images, the pinhole K),
                            cam_pose, Lidar2D (planar ray-cast lidar)
    sim.pbr_scene           the plaza path-traced (Mitsuba: HDRI sky with the sun as a light, textured paving,
                            trees, despeckle + filmic finish) for replaying a sim's log photoreal

A walking quadruped's autonomy (MPC trot, state estimation, A*, visual SLAM, docking) was built on this kit and
lives in its own repository (quadruped-autonomy), with its scene props and charging dock; a multirotor's flight sim
likewise (drone-flight). This repository keeps the robots' CAD (projects/quadruped_qdd.py, projects/fpv_quad_5in.py)
as example designs.
"""
