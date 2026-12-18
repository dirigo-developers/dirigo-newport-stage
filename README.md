# dirigo-newport-stage

[![PyPI version](https://img.shields.io/pypi/v/dirigo-newport-stage)](https://pypi.org/project/dirigo-newport-stage/)

Plugin to use Newport stages and motion controllers in Dirigo.


## Supported Stages and Motion Controllers
- MFA-CC via SMC100-CC
    - Prior to use with Dirigo, in Newport’s SMC100 Utility, open the Parameters tab and select "Download parameters from SmartStage".
    - Keypad jogging mode has not been tested.


## Installation
Once the motor is working properly with Newport's Utility, install this plugin within your Dirigo virtual environment:
```
conda activate dirigo-env
pip install dirigo-newport-stage
```

Then add a `system_config.toml` entry:

#### MFA-CC as an objective Z-axis actuator:
```
[objective_z_scanner]
type = "smc100"
port = "COM2" # edit for your system

# Optional:
# invert_direction = true # Reverse Dirigo's Z direction (default false)
# position_offset = "10 mm" # For setting Dirigo's z=0 (default "0 mm")
```

## Funding

Development of Dirigo has been supported in part by the National Cancer Institute of the National Institutes of Health under award numbers K99CA307867 and R01CA249151.

The content of this repository is solely the responsibility of the authors and does not necessarily represent the official views of the National Institutes of Health.
