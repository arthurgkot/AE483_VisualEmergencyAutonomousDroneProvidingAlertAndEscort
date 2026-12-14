# AE483 Visual Emergency Autonomous Drone Providing Alert and Escort

This project develops a drone-based evacuation assistance system for the Champaign–Urbana deaf community. The `final_code_and_logs` directory contains the flight controller, simulation and test scripts, tuning notebooks, and recorded flight data used during development and evaluation.

## Repository contents

The table below lists all project files and folders (excluding Git's internal `.git` metadata). Notebook descriptions are based on their filenames; open the notebooks for the detailed analysis and outputs.

| Path | Description / use |
| --- | --- |
| `final_code_and_logs/` | Main project directory containing source code, test artifacts, notebooks, and flight logs. |
| `final_code_and_logs/controller_ae483.c` | C controller source for the AE483 drone project. |
| `final_code_and_logs/controller_debug.ipynb` | Notebook for debugging and inspecting controller behavior. |
| `final_code_and_logs/gains.json` | Controller gain configuration used by the project. |
| `final_code_and_logs/milestone03_retune.ipynb` | Notebook for milestone 3 controller retuning. |
| `final_code_and_logs/milestone03_RMSE.ipynb` | Notebook for calculating or reviewing milestone 3 RMSE results. |
| `final_code_and_logs/milestone3_flight.py` | Python script for milestone 3 flight runs. |
| `final_code_and_logs/myclients.py` | Python client/helper code used by the flight scripts. |
| `final_code_and_logs/wind_hover.py` | Python script for hover testing under wind conditions. |
| `final_code_and_logs/battery test code/` | Battery test scripts, notebook, and recorded voltage data. |
| `final_code_and_logs/battery test code/LED_OFF.csv` | Recorded battery test data with the LED off. |
| `final_code_and_logs/battery test code/voltage_flight.py` | Python script for flight voltage/battery testing. |
| `final_code_and_logs/battery test code/VOLT_FINAL_CODE.ipynb` | Notebook containing final battery/voltage test code and analysis. |
| `final_code_and_logs/flight logs/` | Recorded JSON data from controller, wind, storm, and battery flight tests. |
| `final_code_and_logs/flight logs/custom_custom_flight_storm1.json` | Flight log for storm test 1. |
| `final_code_and_logs/flight logs/custom_custom_flight_storm2.json` | Flight log for storm test 2. |
| `final_code_and_logs/flight logs/custom_custom_flight_storm3.json` | Flight log for storm test 3. |
| `final_code_and_logs/flight logs/custom_custom_flight_storm4.json` | Flight log for storm test 4. |
| `final_code_and_logs/flight logs/custom_custom_flight_storm5.json` | Flight log for storm test 5. |
| `final_code_and_logs/flight logs/final_custom_custom_wind2_1.json` | Final custom controller flight log for wind level 2, run 1. |
| `final_code_and_logs/flight logs/final_custom_custom_wind2_2.json` | Final custom controller flight log for wind level 2, run 2. |
| `final_code_and_logs/flight logs/final_custom_custom_wind2_3.json` | Final custom controller flight log for wind level 2, run 3. |
| `final_code_and_logs/flight logs/hover_bat_test_v1.json` | Hover battery test log, version 1. |
| `final_code_and_logs/flight logs/hover_bat_test_v2.json` | Hover battery test log, version 2. |
| `final_code_and_logs/flight logs/milestone3_default_default_1.json` | Milestone 3 default-configuration flight log, run 1. |
| `final_code_and_logs/flight logs/milestone3_default_default_2.json` | Milestone 3 default-configuration flight log, run 2. |
| `final_code_and_logs/flight logs/milestone3_default_default_3.json` | Milestone 3 default-configuration flight log, run 3. |
| `final_code_and_logs/flight logs/milestone3_default_default_4.json` | Milestone 3 default-configuration flight log, run 4. |
| `final_code_and_logs/flight logs/milestone3_default_default_5.json` | Milestone 3 default-configuration flight log, run 5. |
| `final_code_and_logs/flight logs/milestone3_default_default_wind0_1.json` | Milestone 3 default configuration, wind level 0, run 1. |
| `final_code_and_logs/flight logs/milestone3_default_default_wind1_1.json` | Milestone 3 default configuration, wind level 1, run 1. |
| `final_code_and_logs/flight logs/milestone3_default_default_wind2_1.json` | Milestone 3 default configuration, wind level 2, run 1. |
| `final_code_and_logs/flight logs/milestone3_default_default_wind2_2.json` | Milestone 3 default configuration, wind level 2, run 2. |
| `final_code_and_logs/flight logs/milestone3_default_default_wind2_3.json` | Milestone 3 default configuration, wind level 2, run 3. |
| `final_code_and_logs/led test code/` | LED signaling test scripts, including Morse and SOS patterns. |
| `final_code_and_logs/led test code/fire_morse_code.py` | Python implementation/test for the fire Morse signal. |
| `final_code_and_logs/led test code/fire_sos.py` | Python implementation/test for the fire SOS signal. |
| `final_code_and_logs/led test code/led_client_test.py` | Python client test for LED signaling. |
| `final_code_and_logs/led test code/medical_morse_code.py` | Python implementation/test for the medical Morse signal. |
| `final_code_and_logs/led test code/medical_sos.py` | Python implementation/test for the medical SOS signal. |
| `final_code_and_logs/led test code/storm_morse_code.py` | Python implementation/test for the storm Morse signal. |
| `final_code_and_logs/led test code/storm_sos.py` | Python implementation/test for the storm SOS signal. |

## Python dependencies

The repository does not include a dependency manifest, so the required Python packages depend on the course flight environment and the imports used by the scripts/notebooks. Run these files in the same environment used for the course. If an import reports a missing package that is not part of that environment, install it with `python -m pip install <package-name>` (replace the placeholder with the package named in the import error). No additional package requirements can be confirmed from the repository alone.
