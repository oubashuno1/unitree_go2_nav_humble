#!/usr/bin/env python3
# =============================================================================
# Test RL Stair Navigation Script
# =============================================================================
# Purpose: Test RL stair navigation policy in dummy mode (no robot)
# Usage: python3 test_rl_stair_navigation.py --mode dummy
# =============================================================================

import argparse
import sys
import numpy as np

# ROS2 imports for data flow testing
try:
    import rclpy
    from rclpy.node import Node
except ImportError:
    print("Warning: ROS2 not available, running in standalone mode")
    rclpy = None


class RLStairNavigationTester:
    """Test harness for RL stair navigation policy."""

    def __init__(self, mode='dummy'):
        self.mode = mode
        self.model = None
        self.policy = None

        # Observation space (example for GO2 robot)
        # - Linear velocity (3): vx, vy, vz
        # - Angular velocity (3): wx, wy, wz
        # - Projected gravity (3): gravity in body frame
        # - Commands (3): target velocities
        # - Joint positions (12): for each leg
        # - Joint velocities (12): for each leg
        # - Actions (12): joint position targets
        # - Previous actions (12): for temporal differencing
        self.obs_shape = 60  # Typical for Unitree GO2

        # Action space
        # - 12 joint position targets (3 joints per leg * 4 legs)
        self.action_shape = 12

        # History buffer for observations
        self.obs_history = []

    def load_policy(self, model_path=None):
        """Load the RL policy from file."""
        print(f"[RL Tester] Loading policy from: {model_path or 'config/stairs.pt'}")

        if self.mode == 'dummy':
            # Create dummy policy for testing
            print("[RL Tester] Running in dummy mode - using random policy")
            self.model = None
            self.policy = self._dummy_policy
        else:
            # Load real PyTorch model
            try:
                import torch
                if model_path:
                    self.model = torch.load(model_path)
                    self.policy = self.model
                    print(f"[RL Tester] Loaded model with {sum(p.numel() for p in self.model.parameters())} parameters")
            except Exception as e:
                print(f"[RL Tester] Warning: Could not load model: {e}")
                print("[RL Tester] Falling back to dummy mode")
                self.model = None
                self.policy = self._dummy_policy

    def _dummy_policy(self, obs):
        """Random policy for dummy mode testing."""
        return np.random.randn(self.action_shape)

    def run_inference(self, obs=None):
        """Run policy inference."""
        if obs is None:
            obs = np.zeros(self.obs_shape)

        obs = np.array(obs, dtype=np.float32)

        # Ensure correct shape
        if len(obs) != self.obs_shape:
            print(f"[RL Tester] Warning: Observation shape mismatch. Expected {self.obs_shape}, got {len(obs)}")
            obs = np.zeros(self.obs_shape, dtype=np.float32)

        # Run inference
        action = self.policy(obs)

        return action

    def print_info(self):
        """Print observation and action space information."""
        print("\n" + "="*50)
        print("  RL Stair Navigation Policy Information")
        print("="*50)
        print(f"  Mode:        {self.mode}")
        print(f"  Observation shape: {self.obs_shape}")
        print(f"  Action shape:     {self.action_shape}")
        print(f"  Observation space:")
        print(f"    - Linear velocity:   3")
        print(f"    - Angular velocity:  3")
        print(f"    - Projected gravity: 3")
        print(f"    - Commands:          3")
        print(f"    - Joint positions:  12")
        print(f"    - Joint velocities: 12")
        print(f"    - Actions (prev):   12")
        print(f"    - Actions (curr):   12")
        print(f"  Action space:")
        print(f"    - 12 joint position targets")
        print("="*50 + "\n")

    def test_dummy_mode(self):
        """Test the policy with random observations."""
        print("[RL Tester] Running dummy mode test...")
        print("[RL Tester] Generating random observations and testing policy...\n")

        for i in range(5):
            obs = np.random.randn(self.obs_shape).astype(np.float32)
            action = self.run_inference(obs)
            print(f"[RL Tester] Test {i+1}:")
            print(f"  Observation stats: mean={obs.mean():.4f}, std={obs.std():.4f}")
            print(f"  Action stats:      mean={action.mean():.4f}, std={action.std():.4f}")
            print()

        print("[RL Tester] Dummy mode test completed successfully!")


def main():
    parser = argparse.ArgumentParser(
        description='Test RL stair navigation policy in dummy mode'
    )
    parser.add_argument(
        '--mode',
        type=str,
        default='dummy',
        choices=['dummy', 'real'],
        help='Test mode: dummy (random policy) or real (load model)'
    )
    parser.add_argument(
        '--model-path',
        type=str,
        default='config/stairs.pt',
        help='Path to the RL model weights'
    )

    args = parser.parse_args()

    print("="*60)
    print("  RL Stair Navigation Policy Test")
    print("="*60)
    print(f"  Mode: {args.mode}")
    print(f"  Model path: {args.model_path}")
    print("="*60 + "\n")

    # Initialize tester
    tester = RLStairNavigationTester(mode=args.mode)

    # Print policy information
    tester.print_info()

    # Load policy
    tester.load_policy(args.model_path if args.mode == 'real' else None)

    # Run tests based on mode
    if args.mode == 'dummy':
        tester.test_dummy_mode()
    else:
        # Real mode would connect to ROS2 topics
        print("[RL Tester] Real mode requires ROS2 and robot connection")
        if rclpy:
            print("[RL Tester] ROS2 available but real mode not fully implemented")
        else:
            print("[RL Tester] ROS2 not available")

    print("\n[RL Tester] Test completed!")
    return 0


if __name__ == '__main__':
    sys.exit(main())