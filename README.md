# Lab code

Four folders of finished code from the continuum-robot and arm work. Each folder still runs on its own. Open a terminal in that folder and follow its guide.

| Folder | What it is |
| --- | --- |
| `robstride-motor-tuning` | Single-motor home, OCM, and CSP trials, the 3-motor bank tuner, and the graph script. Start with `readme/guide.md`. From this folder: `python home_position/home_position.py`, `python ocm/ocm.py`, `python csp/csp.py`, `python bank/tune.py`, `python graphs/make_graphs.py`. |
| `oneseg-imu-pcc` | One-segment robot: BNO085 tip IMU, PCC view, and 3 RS05 motors on one Teensy link. Start with `source/README.md`. Install with `pip install -r source/requirements.txt`. |
| `bno085-imu` | Teensy sketches that confirm the BNO085 on UART, plus the Python live view. Start with `README.md`. Live plot: `python python/live_orientation.py COM8` (close the Arduino Serial Monitor first). |
| `so101-arm` | Keyboard control and live wrist-camera view for the SO-101 follower. From this folder: `pip install -r requirements.txt`, then `python keyboard_control.py` and `python preview_camera.py`. |

The motor serial library in `robstride-motor-tuning` is based on Eric Weissman's Robstride wrapper (MIT). The license is in `robstride-motor-tuning/LICENSE`.

## Upload with GitHub Desktop

1. On GitHub, create a new empty repository. Do not add a README, license, or `.gitignore` there. This folder already has them.
2. Install [GitHub Desktop](https://desktop.github.com/) and sign in.
3. Choose **File → Add local repository**, then select this folder (`C:\Users\domin\Downloads\lab-code`).
4. If it says this folder is not a Git repository, choose **create a repository** here. Use the same name as the GitHub repo. Commit the files.
5. Click **Publish repository**. Leave "Keep this code private" on unless you want the repo public.

## Upload with PowerShell

After the empty repo exists, replace the URL:

```powershell
cd "$env:USERPROFILE\Downloads\lab-code"
git init -b main
git add .
git commit -m "Add lab motor, IMU, and SO-101 code"
git remote add origin https://github.com/YOUR_USER/YOUR_REPO.git
git push -u origin main
```
