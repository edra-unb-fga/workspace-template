for process in watched:
    OnProcessExit(target_action=process, on_exit=shutdown)
    OnProcessStart(target_action=process, on_start=setup)
    OnProcessIO(target_action=process, on_stdout=capture)
