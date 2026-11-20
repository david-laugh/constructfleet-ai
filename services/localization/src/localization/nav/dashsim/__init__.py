"""Part B A* navigation test dashboard (SIMULATION ONLY).

A Part-B-owned copy of the site dashboard's map view, wired to the existing navigation stack:

    blueprint (nav config file or a dashboard map document, converted by `adapter`)
      -> MultiRobotNavEnv (marl/env.py: continuous poses, motion.py macro-actions, CollisionValidator,
         ExecutionSafetyChecker, Shared World Model, simulated observations)        [reused, not modified]
      -> AStarNavigationController (controllers.py: A* + waypoint follower + replanning) [reused, not modified]
      -> SimSession (session.py): scripted events, per-robot goal check, result records, run control
      -> FastAPI server (server.py) + static page (static/)                            [Part B port 8096]

Nothing here talks to MQTT, the robots or the team dashboard. Every result is a virtual robot's result.
"""
