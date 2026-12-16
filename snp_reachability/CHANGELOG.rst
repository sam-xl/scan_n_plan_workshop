^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package snp_reachability
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add ``check_reachability`` service that reports the number of IK solutions per pose; collisions are not checked yet
* Sample poses about the TCP Z axis, toggled by the ``tool_axis_sampling`` parameter
* Resolve request frames through the environment, falling back to TF2
* Mirror the planning server's environment
* Contributors: Nithish Kumar
