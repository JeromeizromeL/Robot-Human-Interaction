# Robot–human interaction simulator

Try a short conversation with a simulated library lobby robot. Explore what happens when someone declines help, changes their mind, asks for a person or gives an unclear response. All hours and directions are fictional.

The simulator runs locally with Python 3.10 or newer and the standard library. It uses text events and prints replies. It has no robot, camera, microphone, staff notification, or network connection.

![After consent, two unclear replies in a row lead to a staff referral. Stop works at any prompt.](docs/overview.svg)

## Robotics research by Jerome Johny

[**Which joint did the robot limit?**](studies/robosuite-ik/) follows a whole-body controller in the robosuite simulator. A torso speed limit reached an arm joint instead. The study includes a proposed correction, seven regression tests and a method for identifying the limited joints from command logs.

[One-page brief](studies/robosuite-ik/report/jerome-johny-ik-brief.pdf) · [Illustrated report](studies/robosuite-ik/report/jerome-johny-robosuite-ik.pdf) · [Interactive lesson](studies/robosuite-ik/explorer.html) · [Motion comparison](studies/robosuite-ik/figures/tiago-replay.mp4) · [199 paired reaches](studies/robosuite-ik/tracking.html) · [Patch and tests](studies/robosuite-ik/patches/) · [Validation](studies/robosuite-ik/VALIDATION.md)

The [rounded-log exercise](studies/robosuite-ik/rounding.html) asks whether a robot moved faster between readings. It includes a [standalone Python checker](studies/robosuite-ik/rounded_peak.py) and [41 measured samples rounded for the exercise](studies/robosuite-ik/data/rounding/lift.csv).

## Start a session

From the repository directory, run the interactive prompt and enter one event at a time.

```sh
python3 interaction.py
```

Enter `yes`, then `directions`, for a complete conversation. Enter `unclear` to simulate uncertain recognition. A typing mistake leaves the session at the same prompt.

| Event | What happens |
| --- | --- |
| `yes` | Grants consent and opens the question menu. |
| `hours` or `directions` | After consent, gives an answer and ends the session. |
| `unclear` | Repeats the current question once. A second unclear response to that question directs the visitor to a librarian and closes the session. |
| `staff` | Directs the visitor to a librarian immediately. |
| `no` or `stop` | Declines assistance or stops the conversation at any prompt. |
| `timeout` | Simulates inactivity and ends the session. Time is controlled by events. |

## Replay and check a conversation

```sh
python3 interaction.py scenarios/stop.txt
```

Each line in a scenario contains an event followed by an optional expected state. Blank lines and comments beginning with `#` are ignored.

```text
yes       request
unclear   retry_request
stop      stopped
```

The trace shows the resulting state and reply at each step.

```text
[consent] May I help you find your way around the library?
yes -> [request] Would you like the opening hours or directions to the reading room?
unclear -> [retry_request] I didn't catch that. Would you like the opening hours or directions to the reading room?
stop -> [stopped] Stopping now.
```

A replay exits with status 1 for an unexpected state, an invalid event, events after the session closes, or a scenario ending at an active prompt. Use one file per session. Run the tests to check all examples and guard the consent and exit rules.

```sh
python3 -m unittest -v
```
