# ----------UAV Survey Planner


Python notebooks for planning and simulating drone mapping missions. Compare candidate launch sites, estimate RGB and LiDAR coverage, split survey lines into battery-limited sorties, and visualize the mission from takeoff to landing.

The included example uses a DJI Matrice 400 with a Zenmuse L3 to survey Natadesleen Lake. Use it as a starting point for similar survey missions.

## -------------------------Quick start

With Conda installed, run:

```bash
git clone https://github.com/joemcconkey/uav-survey-planner.git
cd uav-survey-planner
conda env create -f environment.yml
conda activate uav-survey-planner
```

Open the folder in VS Code, select `uav-survey-planner` as the notebook kernel, and run all cells in the notebook you want to use.

| File | Purpose |
|---|---|
| `rfp02_config.py` | Shared survey geometry, aircraft and sensor settings, and route and sortie planning logic |
| `RFP02_Mission_Simulation-r0#.ipynb` | Simulates the selected mission and exports route, coverage, and timeline plots, along with CSV results |

The mission notebook saves results in `mission_outputs_r0#/`. Set `export_video = True` to export an MP4. The Conda environment includes FFmpeg.


## -------------------hey team Dec 04 10:30 PM-----------------

*Plotting!!!*

In the new r05 version of the notebook, I've tried to make as many optional fields as I could think of. 

Optional colors for the mission sim mp4 like you suggested, Madeline. 


*Here's kind of the state of things: key dependency chain:*

*AGL bounds -> sensor footprints -> flight-line spacing -> survey speed -> sensor performance checks -> endurance -> sortie allocation -> mission duration*

-- *AGL bounds* The 80–120 m surface-distance envelope centered around 100 m nominal AGL: To make the mission as robust as possible I'm defining a 100 m AGL with upper and lower bounds, so the mission will still work if operators need to fly +- 20 m AGL. 

-- Min I set to 80 m. Found somewhere that the BC Sitka Spruce grows up to 70 m. Combined with 70 sidelap coverage (L3 Manual) this gets us to a spacing of 32 m. 

-- Max is set by RGB too, ~120 m RGB resolution is 2.28 cm/pixel and our requirement is 2.5 cm/pixel. 

*Flight geometry calculations are in rfp02_config.py around line 85 and on*

-- Spacing assigned by worst-case AGL (80 m) and minimum overlap coverage. For LiDAR, swath width is:

W_L = 2H tan(40°) = 134.3 m

s_L = W_L × (1 − 0.50) = 67.1 m

For RGB, dual cameras are assumed symmetrically tilted ±22.5° cross-track, each with 62° × 41.2° FOV and 12288 × 8192 pixels. Crop outer rays to 50°, giving an individual camera footprint width of:

W_RGB = H × [tan(50°) − tan(−8.5°)] = 107.3 m

s_RGB = W_RGB × (1 − 0.70) = 32.2 m

----> *spacing TLDR*: RGB sets max spacing at 32.2 m. 

-- Speed also limited by RGB: Minimum along-track footprint length calculated by projecting tilted camera onto the ground, at worst case AGL 80 m: 

V_max = L_RGB × (1 − 0.80) / t_photo = 10.4 m/s

----> *speed TLDR*: 10 m/s safe max. Chose 12 m/s as a conservative choice for transit speed, since I read somewhere that on water that is the max speed during mild turbulance [sorry I don't have a source but I hope that's reasonable]

-- RGB resolution assessed at its worst case AGL, which is the high one (120 m). 

GSD_max = σ_max(J) = 2.28 cm/pixel < 2.5 cm/pixel

-- LiDAR density at 120 m: 

D = pulse rate / (V × W_L) ≈ 174 pulses/m²

Nominal pulse spacing = 1/√D ≈ 0.076 m

-- *Resolution TLDR*: both are comfortably within QL2 requirements (>= 8 pulses/m^2 and <= 0.35 m spacing)

-- Slant range calculated from the launch site to the furthest point along the actual flight route:

R_max = √(d_horizontal,max² + H_nominal²)


-- *Endurance limits determine how many flight lines we can cover per sortie.*

M400: 9.740 kg with TB100, L3 + connector 1.745 kg, 15.8 kg MTOW.

M_takeoff = 9.740 + 1.745 = 11.485 kg

DJI's 53 min reference is H30T + AP100 at sea level, not L3. Assume 45 min to depletion and reserve 30%:

T_usable = 45 × (1 − 0.3) = 31.5 min

Each sortie is then constrained by:

T_sortie = D_survey/V_survey + D_transit/V_transit + T_climb/descent + T_IMU + N_turns × T_turn

T_sortie ≤ T_usable

Climb/descent 2.5 min combined, 1 min additional IMU allowance per sortie, 6 s turn delay.


Old summary: 

350 kHz and 16 returns are compatible; star-shaped scanning selected for forest penetration (DJI product page). 
Published 120 m LiDAR accuracy (3 cm vertical, 4 cm horizontal) uses linear scanning and exposed checkpoints

For flat terrain, LiDAR width = 2H tan(40°). Dual cameras are assumed symmetrically tilted ±22.5° cross-track; each has 62° × 41.2° FOV, 12288 × 8192 pixels, JPEG 1 s minimum interval. Crop outer rays to 50°. Use the minimum surface distance for overlap and maximum for GSD. The config projects pinhole rays and computes a conservative outer-corner GSD using the largest singular value of the ground projection Jacobian. Side spacing uses 70% overlap of each individual camera width (not combined swath); forward overlap target 80%, speed capped at 10 m/s. These overlap targets are engineering assumptions.

M400: 9.740 kg with TB100, L3 + connector 1.745 kg, 15.8 kg MTOW. DJI's 53 min reference is H30T + AP100 at sea level, not L3. Assume 45 min to depletion and reserve 25% (33.75 min usable). Transit 12 m/s, climb/descent 2.5 min combined, 1 min additional IMU allowance per sortie (confirm actual Pilot 2 procedure), 6 s turn delay. Nine charged TB100 available for nominal sorties plus one spare, no on-site charging. Eight-hour day, 60 min survey control, 35 min setup/packdown, 25 min delay allowance and 7 min QA per sortie are assumptions. Standby aircraft not allocated flight time; payload availability and cost to be confirmed.

Water: preserve all terrestrial cells and a provisional 60 m shoreline water band for RGB; omit only deep interior of traced lake. Island retained. This is an interpretation of MR-01/02 and PR-04, not permission to omit other water or proof of shoreline completeness. Digitization needs validation.

-----------------------------------------------


