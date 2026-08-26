#!/usr/bin/env python3
"""
visualize_and_simulate.py

2Dマップ表示とScenicシミュレーションを同時に実行するスクリプト。
AWSIMでのスポーン位置と比較するための可視化ツール。

使用方法:
    python visualize_and_simulate.py [scenario_file]
    
    デフォルト: /home/shun-lab/ws_origin/move.scenic
"""

import sys
import threading
import time
import math

sys.path.insert(0, '/home/shun-lab/ws_origin/Scenic/src')

# Monkey-patch DynamicScenario._step to debug immediate termination
from scenic.core.dynamics.scenarios import DynamicScenario

original_scenario_step = DynamicScenario._step
def debug_scenario_step(self):
    print(f'[DEBUG _step] _compose={self._compose}, _runningIterator={self._runningIterator}, '
          f'_endWithBehaviors={self._endWithBehaviors}, _elapsedTime={self._elapsedTime}')
    result = original_scenario_step(self)
    print(f'[DEBUG _step] returned: {result}')
    return result

DynamicScenario._step = debug_scenario_step

# Also patch Simulation._run to track exactly where termination occurs
from scenic.core.simulators import Simulation

original_run = Simulation._run
def debug_run(self, dynamicScenario, maxSteps):
    from collections import defaultdict
    from scenic.core.dynamics.actions import _EndSimulationAction, _EndScenarioAction
    from scenic.core.simulators import TerminationType
    from scenic.core.errors import InvalidScenarioError
    
    assert self.currentTime == 0
    
    while True:
        print(f'[DEBUG _run] === Time step {self.currentTime} ===')
        
        # _step already has debug output
        terminationReason = dynamicScenario._step()
        terminationType = TerminationType.scenarioComplete
        
        self.recordCurrentState()
        
        # Run monitors
        newReason = dynamicScenario._runMonitors()
        print(f'[DEBUG _run] _runMonitors() returned: {newReason}')
        if newReason is not None:
            terminationReason = newReason
            terminationType = TerminationType.terminatedByMonitor
        
        # Check if termination reason is set
        print(f'[DEBUG _run] terminationReason after monitors: {terminationReason}')
        if terminationReason is not None:
            print(f'[DEBUG _run] TERMINATING: {terminationType}, {terminationReason}')
            return terminationType, terminationReason
        
        # Check termination conditions
        termCond = dynamicScenario._checkSimulationTerminationConditions()
        print(f'[DEBUG _run] _checkSimulationTerminationConditions() returned: {termCond}')
        if termCond is not None:
            print(f'[DEBUG _run] TERMINATING: simulationTerminationCondition, {termCond}')
            return TerminationType.simulationTerminationCondition, termCond
        
        if maxSteps and self.currentTime >= maxSteps:
            print(f'[DEBUG _run] TERMINATING: timeLimit, reached {maxSteps} steps')
            return TerminationType.timeLimit, f"reached time limit ({maxSteps} steps)"
        
        # Clear lastActions
        for obj in self.objects:
            obj.lastActions = tuple()
        
        # Update agents
        self.agents += [
            obj for obj in self.objects if obj.behavior and obj not in self.agents
        ]
        
        # Compute agent actions
        allActions = defaultdict(tuple)
        schedule = self.scheduleForAgents()
        print(f'[DEBUG _run] agents: {len(self.agents)}, schedule: {len(schedule)}')
        
        for agent in schedule:
            if not agent.behavior:
                continue
            
            actions = agent.behavior._step()
            print(f'[DEBUG _run] agent {type(agent).__name__} behavior._step() returned: {type(actions).__name__}')
            
            if isinstance(actions, _EndSimulationAction):
                print(f'[DEBUG _run] TERMINATING: _EndSimulationAction from behavior')
                return TerminationType.terminatedByBehavior, str(actions)
            elif isinstance(actions, _EndScenarioAction):
                scenario = actions.scenario
                if scenario._isRunning:
                    scenario._stop(actions)
                if scenario is dynamicScenario:
                    print(f'[DEBUG _run] TERMINATING: _EndScenarioAction from behavior')
                    return TerminationType.terminatedByBehavior, str(actions)
                actions = ()
            
            assert isinstance(actions, tuple)
            if len(actions) == 1 and isinstance(actions[0], (list, tuple)):
                actions = tuple(actions[0])
            if not self.actionsAreCompatible(agent, actions):
                raise InvalidScenarioError(
                    f"agent {agent} tried incompatible action(s) {actions}"
                )
            
            allActions[agent] = actions
            agent.lastActions = actions
        
        # Execute actions and step
        print(f'[DEBUG _run] Executing {len(allActions)} agent actions')
        self.actionSequence.append(allActions)
        self.executeActions(allActions)
        
        print(f'[DEBUG _run] Calling self.step()...')
        self.step()
        self.currentTime += 1
        self.updateObjects()
        print(f'[DEBUG _run] Completed step, currentTime now: {self.currentTime}')

Simulation._run = debug_run

import scenic
from scenic.simulators.scenario_simulator.debug import plot_network
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.transforms as transforms

# AWSIM MGRS オフセット (IntegrateScenarioSimulator_Scenic.unity の MgrsPosition 設定から取得)
# シーンファイルで確認: _mgrs._position = {x: 81655.73, y: 50137.43, z: 42.49998}
AWSIM_MGRS_OFFSET_X = 81655.73   # MGRS East
AWSIM_MGRS_OFFSET_Y = 50137.43   # MGRS North
AWSIM_MGRS_OFFSET_Z = 42.49998   # MGRS Altitude



def ros_to_awsim_unity_position(ros_x, ros_y, ros_z, mgrs_offset_x=AWSIM_MGRS_OFFSET_X, 
                                 mgrs_offset_y=AWSIM_MGRS_OFFSET_Y, mgrs_offset_z=AWSIM_MGRS_OFFSET_Z):
    """
    ROS座標系（MGRS local）からAWSIM Unity座標系への変換
    
    Step 1: MGRSオフセットを引く (AWSIM のローカル座標化)
        local_x = ros_x - mgrs_offset_x
        local_y = ros_y - mgrs_offset_y
        local_z = ros_z - mgrs_offset_z
    
    Step 2: ROS (ENU) → Unity (Left-handed) 座標変換
        Unity.x = ROS.x (East → Right)
        Unity.y = ROS.z (Up → Up)
        Unity.z = ROS.y (North → Forward)
    
    Returns:
        (unity_x, unity_y, unity_z) - AWSIM内で表示される座標
    """
    # Step 1: MGRS オフセット適用
    local_x = ros_x - mgrs_offset_x
    local_y = ros_y - mgrs_offset_y
    local_z = ros_z - mgrs_offset_z
    
    # Step 2: ROS → Unity 座標変換
    unity_x = local_x      # East → Right
    unity_y = local_z      # Up → Up
    unity_z = local_y      # North → Forward
    
    return (unity_x, unity_y, unity_z)


def draw_entity(ax, x, y, z, heading, length, width, name, color='red', facecolor='lightcoral'):
    """エンティティ（車両/歩行者）を描画"""
    # matplotlib用に変換（東=0、反時計回り正）
    # Scenic heading: North=0, clockwise positive
    # matplotlib yaw: East=0, counter-clockwise positive
    # 変換式: yaw = π/2 - heading (bridge/utils.pyと同じ)
    yaw_for_plot = math.pi / 2 - heading
    
    # 矩形を作成（中心が原点）
    rect = patches.Rectangle(
        (-length/2, -width/2), length, width,
        linewidth=2, edgecolor=color, facecolor=facecolor, alpha=0.7
    )
    
    # 回転と平行移動の変換を適用
    t = transforms.Affine2D().rotate(yaw_for_plot).translate(x, y) + ax.transData
    rect.set_transform(t)
    ax.add_patch(rect)
    
    # 進行方向を示す矢印
    arrow_len = length * 0.6
    dx = arrow_len * math.cos(yaw_for_plot)
    dy = arrow_len * math.sin(yaw_for_plot)
    ax.arrow(x, y, dx, dy, head_width=0.8, head_length=0.5, fc=color, ec=color)
    
    # ラベル (高度も表示)
    ax.annotate(f'{name}\nz={z:.2f}', (x, y + width/2 + 1), fontsize=9, ha='center', fontweight='bold')


def draw_goal(ax, goal_obj, ego_x, ego_y):
    """ゴール位置を描画"""
    if goal_obj is None:
        return
    
    # goalの座標を取得
    if hasattr(goal_obj, 'position'):
        goal_x = float(goal_obj.position.x)
        goal_y = float(goal_obj.position.y)
    elif hasattr(goal_obj, 'x') and hasattr(goal_obj, 'y'):
        goal_x = float(goal_obj.x)
        goal_y = float(goal_obj.y)
    elif hasattr(goal_obj, '__getitem__'):
        goal_x = float(goal_obj[0])
        goal_y = float(goal_obj[1])
    else:
        return
    
    # ゴールを星マーカーで描画
    ax.plot(goal_x, goal_y, marker='*', markersize=20, color='gold', 
            markeredgecolor='darkorange', markeredgewidth=2, label='Goal')
    ax.annotate('GOAL', (goal_x, goal_y + 3), fontsize=10, ha='center', 
                color='darkorange', fontweight='bold')
    
    # Ego → Goal の点線
    ax.plot([ego_x, goal_x], [ego_y, goal_y], 'g--', linewidth=1.5, alpha=0.6)


def load_traffic_lights(map_path):
    """OSMファイルから信号機（Regulatory Element）の情報を読み込む"""
    import xml.etree.ElementTree as ET
    
    try:
        tree = ET.parse(map_path)
        root = tree.getroot()
        
        # Node座標の読み込み
        nodes = {}
        for node in root.findall('node'):
            nid = int(node.attrib['id'])
            tags = {t.attrib['k']: t.attrib['v'] for t in node.findall('tag')}
            if 'local_x' in tags and 'local_y' in tags:
                nodes[nid] = (float(tags['local_x']), float(tags['local_y']))
                
        # Wayの構成ノード読み込み
        ways = {}
        for way in root.findall('way'):
            wid = int(way.attrib['id'])
            nds = [int(nd.attrib['ref']) for nd in way.findall('nd')]
            ways[wid] = nds
            
        traffic_lights = []
        
        # Relationから信号機リレーションを抽出
        for rel in root.findall('relation'):
            tags = {t.attrib['k']: t.attrib['v'] for t in rel.findall('tag')}
            
            # type=regulatory_element, subtype=traffic_light のものを探す
            if tags.get('type') == 'regulatory_element' and tags.get('subtype') == 'traffic_light':
                tl_id = int(rel.attrib['id'])
                
                # 物理的な位置を探す (role=refers のメンバ)
                # 複数の refers がある場合がある（複数の信号機が連動している場合など）。
                # ここでは全ての refers の重心、または最初に見つかったものを採用する。
                positions = []
                
                for member in rel.findall('member'):
                    if member.attrib['role'] == 'refers':
                        ref_id = int(member.attrib['ref'])
                        m_type = member.attrib['type']
                        
                        if m_type == 'node' and ref_id in nodes:
                            positions.append(nodes[ref_id])
                        elif m_type == 'way' and ref_id in ways:
                            # way (polylinel/polygon) の重心
                            coords = [nodes[n] for n in ways[ref_id] if n in nodes]
                            if coords:
                                avg_x = sum(c[0] for c in coords) / len(coords)
                                avg_y = sum(c[1] for c in coords) / len(coords)
                                positions.append((avg_x, avg_y))
                
                if positions:
                    # 複数の位置がある場合はその平均（グループの中心）とする
                    center_x = sum(p[0] for p in positions) / len(positions)
                    center_y = sum(p[1] for p in positions) / len(positions)
                    traffic_lights.append({'id': tl_id, 'pos': (center_x, center_y)})
                    
        print(f"Loaded {len(traffic_lights)} traffic lights from map.")
        return traffic_lights
        
    except Exception as e:
        print(f"Warning: Failed to load traffic lights: {e}")
        return []


def visualize_scene(scene, network, scenario_file):
    """シーンを可視化（インタラクティブズーム/パン対応）"""
    fig, ax = plot_network(network, figsize=(12, 10))
    
    # 信号機を読み込んでプロット
    # マップパスは決め打ちだが、本当はnetworkから取りたいところ
    # networkオブジェクトにはmap_pathがないため、ハードコードされたパスを使用するか、引数で渡す必要がある
    # ここでは main 関数と同様に固定パスを使用
    map_path = '/home/shun-lab/ws_origin/map/lanelet2_map.osm'
    traffic_lights = load_traffic_lights(map_path)
    
    for tl in traffic_lights:
        x, y = tl['pos']
        # 信号機の位置をプロット
        ax.plot(x, y, 's', color='orange', markersize=6, alpha=0.7, zorder=5)
        # IDを表示
        ax.annotate(str(tl['id']), (x, y), xytext=(3, 3), textcoords='offset points',
                   fontsize=8, color='darkred', weight='bold', zorder=10)
    
    xs = [obj.position.x for obj in scene.objects]
    ys = [obj.position.y for obj in scene.objects]
    margin = 50
    
    # 中心座標
    center_x = (min(xs) + max(xs)) / 2
    center_y = (min(ys) + max(ys)) / 2
    
    # X/Yの範囲の大きい方を使って正方形にする
    range_x = max(xs) - min(xs)
    range_y = max(ys) - min(ys)
    half_size = max(range_x, range_y) / 2 + margin
    
    # 初期表示範囲
    ax.set_xlim(center_x - half_size, center_x + half_size)
    ax.set_ylim(center_y - half_size, center_y + half_size)
    
    # オブジェクトを描画
    ego_x, ego_y = None, None
    goal_obj = None
    
    for obj in scene.objects:
        x, y = obj.position.x, obj.position.y
        z = getattr(obj, 'elevation', 0.0)
        heading = obj.heading
        length = getattr(obj, 'length', 4.0)
        width = getattr(obj, 'width', 1.8)
        obj_type = type(obj).__name__
        
        # Egoか判定
        is_ego = getattr(obj, 'is_ego', False) or obj_type == 'EgoVehicle'
        is_pedestrian = getattr(obj, 'is_pedestrian', False) or obj_type == 'Pedestrian'
        
        if is_ego:
            draw_entity(ax, x, y, z, heading, length, width, 
                       f'Ego ({obj_type})', color='blue', facecolor='lightblue')
            ego_x, ego_y = x, y
            goal_obj = getattr(obj, 'goal', None)
        elif is_pedestrian:
            draw_entity(ax, x, y, z, heading, length, width, 
                       obj_type, color='green', facecolor='lightgreen')
        else:
            draw_entity(ax, x, y, z, heading, length, width, 
                       f'NPC ({obj_type})', color='red', facecolor='lightcoral')
    
    # ゴールを描画
    if ego_x is not None and goal_obj is not None:
        draw_goal(ax, goal_obj, ego_x, ego_y)
    
    # 座標情報をテキストで表示 (ROS座標系 + AWSIM Unity座標系)
    info_text = "=== Entity Positions ===\n"
    info_text += f"MGRS Offset: ({AWSIM_MGRS_OFFSET_X:.2f}, {AWSIM_MGRS_OFFSET_Y:.2f}, {AWSIM_MGRS_OFFSET_Z:.5f})\n"
    info_text += "ROS (x, y, z) → AWSIM Unity (x, y, z)\n\n"
    
    for i, obj in enumerate(scene.objects):
        obj_type = type(obj).__name__
        ros_x, ros_y = obj.position.x, obj.position.y
        ros_z = getattr(obj, 'elevation', 0.0)
        
        # AWSIM Unity座標に変換 (MGRSオフセット適用 + ROS→Unity変換)
        unity_x, unity_y, unity_z = ros_to_awsim_unity_position(ros_x, ros_y, ros_z)
        
        info_text += f"{obj_type}:\n"
        info_text += f"  ROS:   ({ros_x:9.2f}, {ros_y:9.2f}, {ros_z:6.2f})\n"
        info_text += f"  AWSIM: ({unity_x:9.2f}, {unity_y:9.2f}, {unity_z:9.2f})\n"
    
    ax.text(0.02, 0.98, info_text, transform=ax.transAxes, fontsize=9,
            verticalalignment='top', fontfamily='monospace',
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    
    plt.title(f'Scenario: {scenario_file}\n(Scroll to zoom, drag to pan)', fontsize=12)
    plt.legend(loc='upper right')
    
    # マウスホイールでズーム機能を追加
    def on_scroll(event):
        if event.inaxes != ax:
            return
        
        # ズーム倍率
        scale_factor = 1.2
        if event.button == 'up':
            # ズームイン
            scale = 1 / scale_factor
        elif event.button == 'down':
            # ズームアウト
            scale = scale_factor
        else:
            return
        
        # 現在の表示範囲
        xlim = ax.get_xlim()
        ylim = ax.get_ylim()
        
        # マウス位置を中心にズーム
        xdata = event.xdata
        ydata = event.ydata
        
        new_width = (xlim[1] - xlim[0]) * scale
        new_height = (ylim[1] - ylim[0]) * scale
        
        relx = (xlim[1] - xdata) / (xlim[1] - xlim[0])
        rely = (ylim[1] - ydata) / (ylim[1] - ylim[0])
        
        ax.set_xlim([xdata - new_width * (1 - relx), xdata + new_width * relx])
        ax.set_ylim([ydata - new_height * (1 - rely), ydata + new_height * rely])
        
        fig.canvas.draw_idle()
    
    # ドラッグでパン機能を追加
    pan_state = {'dragging': False, 'start_x': None, 'start_y': None, 'xlim': None, 'ylim': None}
    
    def on_press(event):
        if event.inaxes != ax or event.button != 1:
            return
        pan_state['dragging'] = True
        pan_state['start_x'] = event.xdata
        pan_state['start_y'] = event.ydata
        pan_state['xlim'] = ax.get_xlim()
        pan_state['ylim'] = ax.get_ylim()
    
    def on_release(event):
        pan_state['dragging'] = False
    
    def on_motion(event):
        if not pan_state['dragging'] or event.inaxes != ax:
            return
        if pan_state['start_x'] is None or event.xdata is None:
            return
        
        dx = pan_state['start_x'] - event.xdata
        dy = pan_state['start_y'] - event.ydata
        
        ax.set_xlim(pan_state['xlim'][0] + dx, pan_state['xlim'][1] + dx)
        ax.set_ylim(pan_state['ylim'][0] + dy, pan_state['ylim'][1] + dy)
        
        fig.canvas.draw_idle()
    
    # イベントハンドラを接続
    fig.canvas.mpl_connect('scroll_event', on_scroll)
    fig.canvas.mpl_connect('button_press_event', on_press)
    fig.canvas.mpl_connect('button_release_event', on_release)
    fig.canvas.mpl_connect('motion_notify_event', on_motion)
    
    return fig, ax


def run_simulation_with_scene(scenario, scene):
    """生成済みシーンを使用してシミュレーションを実行"""
    print("\n" + "="*60)
    print("Starting Scenic simulation with the visualized scene...")
    print("="*60 + "\n")
    
    try:
        # 既存のシミュレータを使用してシミュレーションを実行
        print("[DEBUG] Getting simulator...")
        simulator = scenario.getSimulator()
        print(f"[DEBUG] Simulator: {simulator}")
        
        print("[DEBUG] Starting simulate()...")
        simulation = simulator.simulate(scene, maxSteps=1000)
        
        if simulation is None:
            print("Simulation rejected (constraints not satisfied)")
            return 1
        
        print(f"[DEBUG] Simulation completed! currentTime={simulation.currentTime}")
        print(f"[DEBUG] Simulation result={simulation.result}")
        print("Simulation completed successfully")
        return 0
        
    except Exception as e:
        print(f"[DEBUG] Simulation error: {e}")
        import traceback
        traceback.print_exc()
        return 1


def update_visualization(ax, fig, scene, network):
    """可視化を更新（シミュレーション中のシーン変更に対応）"""
    ax.clear()
    
    # 地図を再描画
    lanes = network.traffic_lanes
    for lane in lanes:
        if hasattr(lane, 'left_coords') and hasattr(lane, 'right_coords'):
            left_x = [coord[0] for coord in lane.left_coords]
            left_y = [coord[1] for coord in lane.left_coords]
            right_x = [coord[0] for coord in lane.right_coords]
            right_y = [coord[1] for coord in lane.right_coords]
            
            ax.plot(left_x, left_y, 'gray', linewidth=0.5, alpha=0.5)
            ax.plot(right_x, right_y, 'gray', linewidth=0.5, alpha=0.5)
    
    # エンティティを描画
    for obj in scene.objects:
        x, y = obj.position.x, obj.position.y
        heading = getattr(obj, 'heading', 0.0)
        obj_type = type(obj).__name__
        
        if 'Ego' in obj_type:
            color, facecolor = 'blue', 'lightblue'
        elif 'Vehicle' in obj_type:
            color, facecolor = 'red', 'lightcoral'
        else:
            color, facecolor = 'green', 'lightgreen'
        
        ax.plot(x, y, 'o', color=color, markersize=8)
        ax.annotate(obj_type, (x, y), fontsize=8)
    
    fig.canvas.draw_idle()


def main():
    # シナリオファイル
    if len(sys.argv) > 1:
        scenario_file = sys.argv[1]
    else:
        scenario_file = '/home/shun-lab/ws_origin/move.scenic'
    
    print(f"Loading scenario: {scenario_file}")
    
    # シナリオをコンパイル（3Dモード：z軸情報を保持）
    # NOTE: mode2D=True を使うとz軸情報が無視されるため、3Dモードを使用
    scenario = scenic.scenarioFromFile(scenario_file)
    
    # 地図を読み込み
    from scenic.simulators.scenario_simulator.network import load_map
    network = load_map('/home/shun-lab/ws_origin/map/lanelet2_map.osm')
    
    # シーンを一度だけ生成（可視化とシミュレーションで共有）
    print("Generating scene (will be used for both visualization and simulation)...")
    scene, _ = scenario.generate()
    
    # 可視化を表示（ノンブロッキング）
    fig, ax = visualize_scene(scene, network, scenario_file)
    
    print("\n" + "="*60)
    print("3D Map Display Ready (z-axis information preserved)")
    print("="*60)
    print("\nEntity positions shown on map.")
    print("These are the SAME positions that will be used in simulation.")
    print("\nVisualization will remain open during simulation.")
    print("="*60 + "\n")
    
    # ノンブロッキングで表示（すぐに制御を返す）
    plt.ion()  # インタラクティブモード有効化
    plt.show(block=False)
    plt.pause(0.5)  # ウィンドウが描画されるまで少し待つ
    
    # メインスレッドでシミュレーションを実行
    # （Scenicのbehaviorはsignal.alarm()を使用するため、メインスレッドが必須）
    result = run_simulation_with_scene(scenario, scene)
    
    if result == 0:
        print("\n" + "="*60)
        print("Simulation completed successfully!")
        print("="*60)
        print("\nPlot window is still open. Close it to exit.")
        
        # シミュレーション完了後、プロットをブロッキングで表示
        plt.ioff()  # インタラクティブモード無効化
        try:
            plt.show(block=True)
        except KeyboardInterrupt:
            print("\nInterrupted by user.")
    else:
        print("\n" + "="*60)
        print("Simulation failed or was rejected.")
        print("="*60)
    
    plt.close('all')
    print("Visualization closed.")


if __name__ == '__main__':
    main()


