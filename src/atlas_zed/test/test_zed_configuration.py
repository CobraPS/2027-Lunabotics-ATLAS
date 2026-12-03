"""Tests for the ATLAS ZED 2i configuration."""

from pathlib import Path

import yaml


CONFIG_PATH = (
    Path(__file__).resolve().parents[1]
    / 'config'
    / 'zed2i.yaml'
)


def load_zed_parameters():
    """Load the ROS parameters from the ATLAS ZED configuration."""
    with CONFIG_PATH.open(encoding='utf-8') as config_file:
        configuration = yaml.safe_load(config_file)

    return configuration['/**']['ros__parameters']


def test_camera_capture_configuration():
    """Verify the configured camera resolution and frame rate."""
    parameters = load_zed_parameters()
    general = parameters['general']

    assert general['grab_resolution'] == 'HD720'
    assert general['grab_frame_rate'] == 30
    assert general['pub_resolution'] == 'NATIVE'
    assert general['pub_frame_rate'] == 30.0


def test_required_sensor_interfaces_are_enabled():
    """Verify that Issue 20's required sensor outputs are enabled."""
    parameters = load_zed_parameters()

    assert parameters['video']['publish_rgb'] is True
    assert parameters['depth']['publish_depth_map'] is True
    assert parameters['depth']['publish_point_cloud'] is True
    assert parameters['sensors']['publish_imu'] is True


def test_zed_does_not_publish_localization_transforms():
    """Verify that initial integration leaves localization ownership external."""
    parameters = load_zed_parameters()

    assert parameters['pos_tracking']['pos_tracking_enabled'] is False
