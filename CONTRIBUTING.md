# Contributing

This code drives motors on a person, so every change goes through a pull request that a software lead approves.

## Where things are

| Folder | What's in it |
| --- | --- |
| `src/stm32/joint-controller/` | Firmware on the suit's joint boards |
| `src/pi/` | Code on the suit's Raspberry Pi |
| `apis/` | Shared CAN, motor and sensor code |
| `data/` | Logs from suit tests |
| `testing/`, `workshops/` | Bench experiments and learning exercises, which don't run on the suit |

Before changing motor, CAN or sensor code, read the [Pi README](src/pi/README.md) and the [joint controller README](src/stm32/joint-controller/README.md).

## Making a change

1. **Pick an issue** and assign yourself. If there isn't one, ask a lead.
2. **Start a branch** from the latest `main`:

   ```bash
   git switch main
   git pull
   git switch -c fix/pi-stale-imu
   ```

3. **Commit in small steps,** then push your branch:

   ```bash
   git push -u origin fix/pi-stale-imu
   ```

4. **Open a pull request.** If you're stuck or want early feedback, open it as a draft.
5. **Wait for the check.** GitHub compiles the firmware and looks for syntax errors in the Pi code. If it fails, open the check to see why, fix it, and push again.
6. **Get it reviewed.** Make any fixes as new commits. Once a software lead approves, it can be merged.

## Names

- **Branches:** `type/short-description`, such as `fix/pi-stale-imu`.
- **Commits and pull requests:** `type(area): what it does`, such as `fix(pi): stop when imu data is stale`.

| Type | Use it for |
| --- | --- |
| `feat` | Something new |
| `fix` | Fixing a bug |
| `docs` | Documentation |
| `refactor` | Cleaning up code without changing what it does |
| `chore` | Anything else |

## Safety

- **Don't loosen a limit or a stop** unless that's what the issue asks for. That covers torque, current, timeouts, emergency stops and checks for old data.
- **Change both ends.** The firmware and the Pi have to agree on every CAN message, unit and joint number.
- **Say what you ran it on:** your computer, the bench or the suit.
- **Keep private things out.** This repo is public, so no passwords, Pi login details or personal information about pilots.

## Firmware

- Import only the folder that contains the `.project` file into STM32CubeIDE.
- Keep your code between the `USER CODE BEGIN` and `USER CODE END` comments. CubeMX erases anything outside them.
- To change a pin, clock or peripheral, edit the `.ioc` file in CubeMX.
