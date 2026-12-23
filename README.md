# abd-preprov
Pre-provisioning files to work with the Auto Batch Doser (hw2.1+)

Units pre-provisioned with this should show up in ESPHome to adopt:
<img width="984" height="274" alt="image" src="https://github.com/user-attachments/assets/d70e361c-101f-4662-bf4d-2870a2cf047f" />

They can then be added into Home Assistant, auto-discovered in Integrations:
<img width="493" height="298" alt="image" src="https://github.com/user-attachments/assets/90a02265-17a4-4120-8429-088afdca1b2d" />

## New in v3
v3 needs ESPHome 2026.12 or newer.

- **Doser firmware updates from Home Assistant.** The doser's own firmware comes inside this ESPHome build. If it's newer than what the doser is running, "Doser Firmware" shows an update in Home Assistant. Press Install and it goes over the Grove cable in about 5 seconds, as long as no pump is running.
- **A "Reflash Doser Firmware" button.** It puts the same firmware on again, if a doser ever needs it.
- **A copy of the config on the device.** If you lose your yaml, `esphome recover-yaml --device` with the device's address gets it back. Passwords and keys are left out of the copy. Without an API encryption key, anyone on your network can read it.

### Dosers on firmware older than 6.0.0
Pumps and calibration work as before. To update this way, the doser first needs firmware 6.0.0 or newer flashed once with an ST-Link. Until then Home Assistant won't offer the update.
