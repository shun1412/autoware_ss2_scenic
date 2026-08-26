#!/usr/bin/env python3
"""Pure simulation test without visualization.

This script runs only the simulation to diagnose termination issues.
"""

import sys
import logging

# Enable debug logging
logging.basicConfig(level=logging.DEBUG, format='%(name)s - %(levelname)s - %(message)s')

sys.path.insert(0, '/home/shun-lab/ws_origin/Scenic/src')

# Monkey-patch DynamicScenario._step to debug what happens
from scenic.core.dynamics.scenarios import DynamicScenario

original_scenario_step = DynamicScenario._step
def debug_scenario_step(self):
    print(f'\n=== DynamicScenario._step() DEBUG ===')
    print(f'  _compose = {self._compose}')
    print(f'  _runningIterator = {self._runningIterator}')
    print(f'  _endWithBehaviors = {self._endWithBehaviors}')
    print(f'  _timeLimitInSteps = {self._timeLimitInSteps}')
    print(f'  _elapsedTime = {self._elapsedTime}')
    print(f'  _terminationConditions = {self._terminationConditions}')
    print(f'  _agents = {self._agents}')
    
    # Call original
    result = original_scenario_step(self)
    
    print(f'  _step() returned: {result}')
    print(f'=== END DynamicScenario._step() ===\n')
    
    return result

DynamicScenario._step = debug_scenario_step


# Monkey-patch Simulation._run
from scenic.core.simulators import Simulation

original_run = Simulation._run
def debug_run(self, dynamicScenario, maxSteps):
    print(f'\n=== Simulation._run() DEBUG ===')
    print(f'dynamicScenario._compose = {dynamicScenario._compose}')
    print(f'dynamicScenario._endWithBehaviors = {dynamicScenario._endWithBehaviors}')
    print(f'dynamicScenario._timeLimit = {dynamicScenario._timeLimit}')
    print(f'dynamicScenario._timeLimitInSteps = {dynamicScenario._timeLimitInSteps}')
    print(f'maxSteps = {maxSteps}')
    print(f'=== END Simulation._run() DEBUG ===\n')
    
    return original_run(self, dynamicScenario, maxSteps)

Simulation._run = debug_run


import scenic

def main():
    scenario_file = '/home/shun-lab/ws_origin/test.scenic'
    
    print(f"Loading scenario: {scenario_file}")
    scenario = scenic.scenarioFromFile(scenario_file)
    
    print("Generating scene...")
    scene, _ = scenario.generate()
    
    print(f"\nScene objects:")
    for obj in scene.objects:
        print(f"  {type(obj).__name__}: behavior={getattr(obj, 'behavior', None)}")
    
    print("\n" + "="*60)
    print("Starting simulation (connecting to SS2)...")
    print("="*60 + "\n")
    
    try:
        simulator = scenario.getSimulator()
        simulation = simulator.simulate(scene, maxSteps=100)
        
        if simulation is None:
            print("Simulation rejected")
            return 1
        
        print(f"\nSimulation completed! currentTime={simulation.currentTime}")
        print(f"Result: {simulation.result}")
        return 0
        
    except Exception as e:
        print(f"Simulation error: {e}")
        import traceback
        traceback.print_exc()
        return 1


if __name__ == '__main__':
    sys.exit(main())
