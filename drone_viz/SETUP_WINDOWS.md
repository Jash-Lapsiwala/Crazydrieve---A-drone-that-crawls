# Windows 10/11 setup from zero

1. Install **Git for Windows** from <https://git-scm.com/download/win>. Defaults are fine.
2. Install **Python 3.12 (64-bit)** from <https://www.python.org/downloads/windows/>. Tick **Add python.exe to PATH**. Python 3.12 is the safest middle of the supported 3.10–3.13 range for the pinned NumPy 2.2.6, SciPy 1.15.3, and PyQt6 6.7.1 packages.
3. Open PowerShell and clone the repository:

   ```powershell
   git clone <REPOSITORY-URL>
   cd Crazydrieve---A-drone-that-crawls
   ```

4. If PowerShell blocks local scripts, enable signed/local scripts for your account once:

   ```powershell
   Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
   ```

5. Run the safe, repeatable setup. It creates only `drone_viz\.venv` and installs the pinned toolkit dependencies:

   ```powershell
   .\drone_viz\setup.ps1
   .\drone_viz\.venv\Scripts\Activate.ps1
   python -m drone_viz.doctor
   python -m drone_viz.demo
   ```

Offline analysis needs only Python and these packages. It does **not** need a drone, Crazyradio, WSL, MATLAB, or a firmware toolchain. MATLAB/Simulink and firmware tools are only for model work or compiling/flashing firmware.

## Flight-day radio setup

The script uses `radio://0/80/2M`. Install the Crazyradio Windows USB driver using the current official Bitcraze instructions: <https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/#windows>. The usual Windows method is Zadig: select the Crazyradio device and install the WinUSB driver. Re-check the linked page on flight day because driver guidance can change.

Connect the Crazyradio PA, power the Crazyflie, then run:

```powershell
python -m drone_viz.doctor
```

The USB check should pass. The original script's scan should report the expected URI before flight. These hardware steps were documented from Bitcraze guidance but could not be tested in this development environment.

Bitcraze cfclient is useful for firmware and connectivity checks. Close it before running the scripted flight: cfclient and the script cannot own the same Crazyradio at the same time.
