# Longitudinal Maneuvers Testing Tool

Test your vehicle's longitudinal control tuning with this tool. The tool will test the vehicle's ability to follow a few longitudinal maneuvers and includes a tool to generate a report from the route.

<details><summary>Sample snapshot of a report.</summary><img width="600px" src="https://github.com/user-attachments/assets/d18d0c7d-2bde-44c1-8e86-1741ed442ad8"></details>

## Instructions

1. Check out a development branch such as `master` on your comma device.
2. Locate either a large empty parking lot or road devoid of any car or foot traffic. Flat, straight road is preferred. The full maneuver suite can take 1 mile or more if left running, however it is recommended to disengage openpilot between maneuvers and turn around if there is not enough space.
3. Turn off the vehicle and set this parameter which will signal to openpilot to start the longitudinal maneuver daemon:

   ```sh
   echo -n 1 > /data/params/d/LongitudinalManeuverMode
   ```

4. Turn your vehicle back on. You will see the "Longitudinal Maneuver Mode" alert:

   ![videoframe_6652](https://github.com/user-attachments/assets/e9d4c95a-cd76-4ab7-933e-19937792fa0f)

5. Ensure the road ahead is clear, as openpilot will not brake for any obstructions in this mode. Once you are ready, press "Set" on your steering wheel to start the tests. The tests will run for about 4 minutes. If you need to pause the tests, press "Cancel" on your steering wheel. You can resume the tests by pressing "Resume" on your steering wheel. 

   **Note:** For GM cars, it is recommended to hold down the resume button for all low-speed tests (starting, stopping and creep) to avoid the car entering standstill.

   ![cog-clip-00 01 11 250-00 01 22 250](https://github.com/user-attachments/assets/c312c1cc-76e8-46e1-a05e-bb9dfb58994f)

6. When the testing is complete, you'll see an alert that says "Maneuvers Finished." Complete the route by pulling over and turning off the vehicle.

   ![fin2](https://github.com/user-attachments/assets/c06960ae-7cfb-44af-beaa-4dc28848e49d)

7. Visit https://connect.comma.ai and locate the route(s). They will stand out with lots of orange intervals in their timeline. Ensure "All logs" show as "uploaded."

   ![image](https://github.com/user-attachments/assets/cfe4c6d9-752f-4b24-b421-4b90a01933dc)

8. Gather the route ID and then run the report generator. The file will be exported to the same directory:

    ```sh
    $ python openpilot/tools/longitudinal_maneuvers/generate_report.py 57048cfce01d9625/0000010e--5b26bc3be7 'pcm accel compensation'

    processing report for LEXUS_ES_TSS2
    plotting maneuver: start from stop, runs: 4
    plotting maneuver: creep: alternate between +1m/s^2 and -1m/s^2, runs: 2
    plotting maneuver: gas step response: +1m/s^2 from 20mph, runs: 2

    Report written to /home/batman/openpilot/tools/longitudinal_maneuvers/longitudinal_reports/LEXUS_ES_TSS2_57048cfce01d9625_0000010e--5b26bc3be7.html
    ```

You can reach out on [Discord](https://discord.comma.ai) if you have any questions about these instructions or the tool itself.

## Maneuver sets

`LongitudinalManeuverSet` picks which maneuvers run. It defaults to `stock` (the suite above).

| Set | Maneuvers | Where |
| :--- | :--- | :--- |
| `stock` | stop, start, creep, ±1 m/s² and −3.5 / +2 m/s² steps from 20 mph | empty parking lot |
| `subaru_highway` | start and creep from stop, hold speed and ±0.5 to ±2 m/s² steps at 45 mph, hold and +0.5 m/s² at 65 mph | long, empty, straight road where those speeds are legal |

Set it with the device on and the car off (both `LongitudinalManeuverMode` and `LongitudinalManeuverSet` clear when openpilot starts and when the car goes offroad, so set both just before starting the car):

```sh
echo -n subaru_highway > /data/params/d/LongitudinalManeuverSet
echo -n 1 > /data/params/d/LongitudinalManeuverMode
```

**Note for Subaru Global Gen1 (`pcmCruise=True`):** Stock EyeSight may refuse to engage via "Set" while stopped with no lead car. Engage above ~20 mph and let `maneuversd` bring the car to a stop for the 0 mph launch/creep maneuvers; press Cancel to pause and Resume when repositioned between speed bands.

### Subaru report

`subaru_report.py` adds what was sent to the car (`Cruise_Throttle`, `Cruise_RPM`, `Brake_Pressure`), the engine RPM, and the road grade estimate to each run, and can overlay two routes:

```sh
python openpilot/tools/longitudinal_maneuvers/subaru_report.py <route> [<compare route>] --labels baseline new
```
