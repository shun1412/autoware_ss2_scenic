"""ScenarioSimulator v2 用の拡張ビヘイビア。

このモジュールは、model.scenic にある基本的なもの以外の追加のビヘイビアを提供します。
加速、減速、車線変更、軌道追従などの高度なビヘイビアが必要な場合に、このモジュールをインポートしてください。

基本的なビヘイビア（AutowareBehavior、DriveBehavior、WalkBehavior、FollowLaneBehavior）は、
model.scenic をインポートした際に既に利用可能です。

使用例:
    model scenic.simulators.scenario_simulator.model
    from scenic.simulators.scenario_simulator.behaviors import AccelerateBehavior
"""

from scenic.simulators.scenario_simulator.actions import (
    SetVelocityAction,
    SetAccelerationAction,
    FollowLaneAction,
    FollowTrajectoryAction,
    LaneChangeAction,
    DespawnEntityAction,
)


# ============================================================
# 拡張 Ego ビヘイビア
# ============================================================

behavior WaitForAutoware():
    """Autoware の初期化完了を待機します。
    
    このビヘイビアは、Autoware の準備ができるまでシナリオの実行を一時停止するために
    使用できます。
    
    注意: このビヘイビアは非推奨です。より具体的な WaitForAutowareDriving() を
    使用してください。
    """
    while True:
        wait


# ============================================================
# Autoware 状態待機ビヘイビア（NPC用）
# ============================================================

behavior WaitForAutowareDriving(ego_vehicle, then_behavior=None):
    """Autoware が DRIVING 状態になるまで待機し、その後オプションで別ビヘイビアを実行します。
    
    NPC車両/歩行者用のビヘイビアで、Egoの autoware_state が "DRIVING" になるまで
    待機し、その後で本来の動作（then_behavior）を開始します。
    
    これにより、NPCの動作開始タイミングをAutowareの自己位置推定＋ゴール設定完了と
    同期させることができます。
    
    引数:
        ego_vehicle: 監視対象のEgoVehicleオブジェクト。
        then_behavior: DRIVING状態検出後に実行するビヘイビア（オプション）。
                       Noneの場合は待機のみ行い、その後静止します。
    
    使用例:
        # 基本的な使用法（Egoが走行開始するまで静止）
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareDriving(ego)
        
        # 走行開始後に特定の速度で走行
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareDriving(ego, DriveBehavior(15.0))
        
        # 走行開始後にカスタムビヘイビアを実行
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareDriving(ego, MyCustomBehavior())
    """
    # Phase 1: Wait until Autoware reaches DRIVING state
    driving_detected = False
    
    while not driving_detected:
        # Get Ego's autoware_state
        state = ego_vehicle.autoware_state
        
        if state == "DRIVING":
            driving_detected = True
        else:
            # Stay stopped while waiting
            take SetVelocityAction(0.0)
        wait
    
    # Phase 2: Execute the then_behavior if provided
    if then_behavior is not None:
        do then_behavior
    else:
        # No behavior specified - just stay stopped
        take SetVelocityAction(0.0)
        while True:
            wait


behavior WaitForAutowareState(ego_vehicle, target_state, then_behavior=None):
    """Autoware が指定された状態になるまで待機し、その後オプションで別ビヘイビアを実行します。
    
    WaitForAutowareDriving のより汎用的なバージョンで、任意のAutoware状態を
    待機対象として指定できます。
    
    引数:
        ego_vehicle: 監視対象のEgoVehicleオブジェクト。
        target_state: 待機対象のAutoware状態文字列。
                      例: "DRIVING", "WAITING_FOR_ENGAGE", "ARRIVED_GOAL"
        then_behavior: 目標状態検出後に実行するビヘイビア（オプション）。
    
    使用例:
        # Autowareがエンゲージ待ちになるまで待機
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareState(ego, "WAITING_FOR_ENGAGE", DriveBehavior(10.0))
    """
    state_detected = False
    
    while not state_detected:
        state = ego_vehicle.autoware_state
        
        if state == target_state:
            state_detected = True
        else:
            take SetVelocityAction(0.0)
        wait
    
    if then_behavior is not None:
        do then_behavior
    else:
        take SetVelocityAction(0.0)
        while True:
            wait


behavior WaitForAutowareDrivingThenDrive(ego_vehicle, target_speed=10.0):
    """Autoware が DRIVING 状態になるまで待機し、その後指定速度で走行します。
    
    WaitForAutowareDriving(ego, DriveBehavior(speed)) のショートカット。
    
    引数:
        ego_vehicle: 監視対象のEgoVehicleオブジェクト。
        target_speed: DRIVING状態検出後の走行速度 (m/s) (デフォルト: 10.0)。
    
    使用例:
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareDrivingThenDrive(ego, 15.0)
    """
    # Wait for DRIVING state
    while ego_vehicle.autoware_state != "DRIVING":
        take SetVelocityAction(0.0)
        wait
    
    # Start driving
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior WaitForAutowareDrivingThenFollowLane(ego_vehicle, target_speed=10.0, lanelet_ids=None):
    """Autoware が DRIVING 状態になるまで待機し、その後車線追従を開始します。
    
    WaitForAutowareDriving(ego, FollowLaneBehavior(speed)) のショートカット。
    
    引数:
        ego_vehicle: 監視対象のEgoVehicleオブジェクト。
        target_speed: DRIVING状態検出後の走行速度 (m/s) (デフォルト: 10.0)。
        lanelet_ids: オプションのルート用lanelet IDリスト。
    
    使用例:
        npc = new NPCVehicle at spawn_point,
            with behavior WaitForAutowareDrivingThenFollowLane(ego, 12.0)
    """
    # Wait for DRIVING state
    while ego_vehicle.autoware_state != "DRIVING":
        take SetVelocityAction(0.0)
        wait
    
    # Start lane following
    take FollowLaneAction(target_speed, lanelet_ids)
    while True:
        wait


# ============================================================
# Explicit despawn behaviors
# ============================================================

behavior DespawnAfterSimulationTime(target_time_s, reason=""):
    """Despawn the current entity after the simulation reaches target_time_s."""
    while simulation().currentRealTime < target_time_s:
        wait

    take DespawnEntityAction(reason=reason)
    while True:
        wait


behavior DespawnWhenRouteProgressAtLeast(ego_vehicle, threshold, reason=""):
    """Despawn the current entity once Ego route_progress reaches threshold."""
    while True:
        progress = ego_vehicle.route_progress
        if progress >= 0.0 and progress >= threshold:
            break
        wait

    take DespawnEntityAction(reason=reason)
    while True:
        wait


behavior DespawnWhenAutowareState(ego_vehicle, target_state, reason=""):
    """Despawn the current entity once Ego autoware_state matches target_state."""
    while ego_vehicle.autoware_state != target_state:
        wait

    take DespawnEntityAction(reason=reason)
    while True:
        wait


# ============================================================
# 拡張 NPC 車両ビヘイビア
# ============================================================

behavior AccelerateBehavior(target_speed, acceleration=2.0):
    """目標速度まで加速します。
    
    引数:
        target_speed: 目標速度 (m/s)。
        acceleration: 加速度 (m/s^2) (デフォルト: 2.0)。
    """
    take SetAccelerationAction(acceleration)
    while self.speed < target_speed:
        wait
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior DecelerateBehavior(target_speed, deceleration=2.0):
    """目標速度まで減速します。
    
    引数:
        target_speed: 目標速度 (m/s)。
        deceleration: 減速度 (m/s^2) (デフォルト: 2.0)。
    """
    take SetAccelerationAction(-abs(deceleration))
    while self.speed > target_speed:
        wait
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior StopBehavior(deceleration=3.0):
    """完全に停止します。
    
    引数:
        deceleration: 減速度 (m/s^2) (デフォルト: 3.0)。
    """
    take SetAccelerationAction(-abs(deceleration))
    while self.speed > 0.1:
        wait
    take SetVelocityAction(0.0)
    while True:
        wait


behavior ChangeLaneBehavior(direction):
    """指定された方向に車線変更します。
    
    引数:
        direction: "left" または "right"。
    """
    take LaneChangeAction(direction=direction)
    while True:
        wait


behavior FollowTrajectoryBehavior(waypoints, times=None):
    """定義された軌道に従います。
    
    引数:
        waypoints: (x, y, z, heading) のタプルのリスト。
        times: 到着時間のオプションリスト。
    """
    take FollowTrajectoryAction(waypoints, times)
    while True:
        wait


# ============================================================
# 拡張歩行者ビヘイビア
# ============================================================

behavior StandBehavior():
    """静止するビヘイビア。"""
    take SetVelocityAction(0.0)
    while True:
        wait


behavior ParkedVehicleBehavior():
    """完全に停止した駐車車両のビヘイビア。
    
    車両用の停止状態を維持するビヘイビア。
    歩行者の StandBehavior と異なり、車両に最適化されています。
    """
    take SetVelocityAction(0.0)
    while True:
        wait


behavior RunBehavior(target_speed=3.0):
    """歩行者の走行ビヘイビア。
    
    引数:
        target_speed: 目標走行速度 (m/s) (デフォルト: 3.0)。
    """
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior CrossRoadBehavior(target_speed=1.4):
    """道路を横断する歩行者のビヘイビア。
    
    引数:
        target_speed: 歩行速度 (m/s)。
    """
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior DriveAndStopBehavior(target_speed=5.0, stop_distance=10.0):
    """指定距離を走行後に停止するビヘイビア。
    
    引数:
        target_speed: 走行速度 (m/s) (デフォルト: 5.0)。
        stop_distance: 停止するまでの走行距離 (m) (デフォルト: 10.0)。
    """
    # 初期位置を記録
    initial_x = self.position.x
    initial_y = self.position.y
    
    # 走行開始
    take SetVelocityAction(target_speed)
    
    while True:
        # 走行距離を計算（ユークリッド距離）
        dx = self.position.x - initial_x
        dy = self.position.y - initial_y
        current_distance = (dx * dx + dy * dy) ** 0.5
        
        if current_distance >= stop_distance:
            # 指定距離に達したら停止
            take SetVelocityAction(0.0)
        wait


# ============================================================
# エッジケース歩行者ビヘイビア
# ============================================================

behavior DangerousCrossingBehavior(target_speed=1.4, stop_in_road=False, stop_distance=3.0):
    """車両接近中に道路を横断する危険ビヘイビア。
    
    エッジケーステスト用：歩行者が車両の接近を無視して横断を開始し、
    オプションで道路中央で一時停止する。
    
    引数:
        target_speed: 歩行速度 (m/s) (デフォルト: 1.4)。
        stop_in_road: Trueの場合、道路中央で一時停止する (デフォルト: False)。
        stop_distance: 停止開始距離 (m) (デフォルト: 3.0)。
    
    使用例:
        pedestrian = Pedestrian at crosswalk_start,
            with behavior DangerousCrossingBehavior(stop_in_road=True)
    """
    initial_x = self.position.x
    initial_y = self.position.y
    stopped = False
    
    take SetVelocityAction(target_speed)
    
    while True:
        # 走行距離を計算
        dx = self.position.x - initial_x
        dy = self.position.y - initial_y
        distance = (dx * dx + dy * dy) ** 0.5
        
        # 道路中央で一時停止（オプション）
        if stop_in_road and not stopped and stop_distance < distance < (stop_distance + 1.5):
            take SetVelocityAction(0.0)
            stopped = True
        elif stopped and distance >= (stop_distance + 1.5):
            # 停止後に再開
            take SetVelocityAction(target_speed)
        wait


behavior RandomWalkBehavior(speed=1.2, direction_change_steps=150):
    """ランダムな方向に歩行するビヘイビア。
    
    指定ステップ数ごとにランダムに方向を変えながら歩行する。
    予測不可能な歩行者動作のテストに使用。
    
    引数:
        speed: 歩行速度 (m/s) (デフォルト: 1.2)。
        direction_change_steps: 方向を変えるステップ間隔 (デフォルト: 150、約3秒@50Hz)。
    
    使用例:
        pedestrian = Pedestrian at sidewalk,
            with behavior RandomWalkBehavior(speed=1.0)
    """
    import random
    
    step_count = 0
    
    take SetVelocityAction(speed)
    
    while True:
        step_count += 1
        if step_count >= direction_change_steps:
            # ランダムな速度変化（50%〜150%の範囲）
            speed_factor = random.uniform(0.5, 1.5)
            new_speed = speed * speed_factor
            take SetVelocityAction(new_speed)
            step_count = 0
        wait


behavior SuddenDashBehavior(wait_steps=100, dash_speed=5.0):
    """静止後に突然飛び出すビヘイビア。
    
    一定ステップ静止した後、高速で道路に飛び出す危険動作。
    自動運転システムの急制動テストに使用。
    
    引数:
        wait_steps: 静止ステップ数 (デフォルト: 100、約2秒@50Hz)。
        dash_speed: 飛び出し速度 (m/s) (デフォルト: 5.0)。
    
    使用例:
        pedestrian = Pedestrian at sidewalk_edge,
            with behavior SuddenDashBehavior(wait_steps=75)
    """
    # 静止して待機
    take SetVelocityAction(0.0)
    for _ in range(wait_steps):
        wait
    
    # 突然飛び出す
    take SetVelocityAction(dash_speed)
    while True:
        wait


behavior HesitantCrossingBehavior(speed=1.2, walk_steps_min=20, walk_steps_max=60, hesitate_steps_min=10, hesitate_steps_max=30):
    """ためらいながら横断するビヘイビア。
    
    開始→停止→再開を繰り返しながら横断する不確定動作。
    予測困難な歩行者のテストに使用。
    
    引数:
        speed: 歩行速度 (m/s) (デフォルト: 1.2)。
        walk_steps_min: 歩行最小ステップ数 (デフォルト: 20)。
        walk_steps_max: 歩行最大ステップ数 (デフォルト: 60)。
        hesitate_steps_min: ためらい最小ステップ数 (デフォルト: 10)。
        hesitate_steps_max: ためらい最大ステップ数 (デフォルト: 30)。
    
    使用例:
        pedestrian = Pedestrian at crosswalk,
            with behavior HesitantCrossingBehavior()
    """
    import random
    
    while True:
        # 歩行（ランダムなステップ数）
        walk_steps = random.randint(walk_steps_min, walk_steps_max)
        take SetVelocityAction(speed)
        for _ in range(walk_steps):
            wait
        
        # ためらい停止（ランダムなステップ数）
        hesitate_steps = random.randint(hesitate_steps_min, hesitate_steps_max)
        take SetVelocityAction(0.0)
        for _ in range(hesitate_steps):
            wait


behavior WalkAndStopBehavior(target_speed=1.4, stop_distance=5.0):
    """指定距離を歩行後に停止するビヘイビア。
    
    歩行者版のDriveAndStopBehavior。横断歩道上での使用を想定。
    
    引数:
        target_speed: 歩行速度 (m/s) (デフォルト: 1.4)。
        stop_distance: 停止するまでの歩行距離 (m) (デフォルト: 5.0)。
    
    使用例:
        pedestrian = Pedestrian at crosswalk_start,
            with behavior WalkAndStopBehavior(stop_distance=3.5)
    """
    initial_x = self.position.x
    initial_y = self.position.y
    
    take SetVelocityAction(target_speed)
    
    while True:
        dx = self.position.x - initial_x
        dy = self.position.y - initial_y
        current_distance = (dx * dx + dy * dy) ** 0.5
        
        if current_distance >= stop_distance:
            take SetVelocityAction(0.0)
        wait
