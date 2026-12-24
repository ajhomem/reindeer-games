# Project guidelines

How changes to the reindeer lights are requested, built, installed and recorded. Every role follows these. Compliance keeps this document.

Last updated: 2026-12-24

## Roles

| Role | Owns |
| --- | --- |
| **Albert** | Makes the requests. Approves cost, parts and installs, and confirms what works on the real lights. |
| **Coordinator** | Takes requests, carries work between roles, and brings Albert questions and approvals. |
| **Compliance** | The feature list and these guidelines. Scopes each request and makes all GitHub pushes. |
| **Electrical Engineer** | Wiring, power, physical layout, the build plan and the cost sheet. |
| **Software Engineer** | The firmware and dashboard: design, build, test and install. |

## Workflow for a change

1. **Request.** Albert asks for a change, and the Coordinator sends it to Compliance.
2. **Scope.** Compliance checks it against the feature list and these guidelines, then says whether it needs hardware, software or both, and what "done" means.
3. **Hardware first, if needed.** Electrical proposes the change to the build plan, drawings and cost sheet as a before/after. Albert approves it, including any added cost or parts, before dependent software work starts.
4. **Build and test.** Software builds it, tests it, and tags it with the build date and time.
5. **Install.** Albert approves the install. Software installs on one reindeer first, then the rest.
6. **Verify.** Albert confirms it works on the real lights.
7. **Record.** Compliance updates the records and pushes the build to GitHub without asking again.

### Reporting back

When a role finishes a step or needs an answer, it reports to the Coordinator with what is ready and what the next step is. The Coordinator brings it to Albert in the project chat, so requests, answers and approvals are all recorded in one place.

### Fast lane

A small fix goes straight to Software when it changes no hardware, cost, firmware or feature. Dashboard wording and colors are typical examples. The install still needs Albert's approval. The fix is pushed only after Albert confirms it works, and Compliance records it afterward. If a fix turns out to need any of those changes, it goes back to step 2.

### What a scope says

- What was asked, in one or two sentences.
- Whether it is new, a change to a listed feature, or already on the list.
- Hardware, software or both, and which boards are affected.
- What "done" means: what Albert should be able to see on the real lights.

## Standing rules

### Private information

This repository is public. Never commit:

- Keys and passwords, including the firmware update key (`ota_key.h`, `ota_key.txt`), SSH keys and logins.
- Home network details: IP addresses, hostnames, Wi-Fi names, usernames and the MAC addresses of real boards.
- Personal details: email addresses, street addresses, folder paths from a personal computer, and when anyone is away from home.
- Files the Pi writes for itself, such as `nodes.json`, `schedule.json` and logs. Use an example file with made-up values instead.
- Compiled firmware and backup copies.

Check screenshots, issues and pull request text as well as files. Compliance checks every push before it goes out. If something private does get published, tell Albert right away. Deleting it later does not undo it, so a leaked key or password must be changed.

### Changes to physical documents and designs

This covers the wiring drawings, physical layout, build plan and cost sheet.

- Show Albert every change as a proposed before/after: what it says or looks like now, what it would become, and why.
- For a drawing, show both versions. For the cost sheet, show the old and new amounts and the difference in the total.
- The current version stays in place until Albert approves the new one.

### Backups

- Back up what is on the Pi before every install, with the date and time in the backup's name.
- Say in the install report where the backup is and how to go back to it.
- If the controller does not come back after an install, restore the backup first and investigate second.

### Build tags

- Tag every firmware build with its build date and time, in the form `reindeer_node_2026-12-14_2027`.
- Tag every dashboard build the same way, in the form `dash_2026-12-07_2055`. Update the tag shown on the Firmware screen each time the page changes.
- Name the build in the install report, so that it is always clear which one was verified.

### Installs

- No install without Albert's approval, however small the change is.
- One reindeer first. Go on to the rest only when that one works.
- Build for the right chip. The ESP32-S3 bridge needs its own build and is updated by USB.
- Run only one bridge at a time.
- Boards must share the same protocol version and Long Range setting, or they can't hear each other. A change to either one means updating every board.

### GitHub

- Only Compliance pushes, and only builds that Albert has confirmed on the real lights. Unverified builds are never pushed.
- The version pushed is the version that was verified, with no extra changes added.
- A change to these records that doesn't come from a verified build, such as a new rule, needs Albert's OK first.

## Records

These files are the source of truth. Read the relevant ones before starting work.

| Record | Kept by |
| --- | --- |
| [Feature list](FEATURES.md) | Compliance |
| Guidelines (this document) | Compliance |
| [Build plan](build-plan.md) and [wiring drawings](outdoor-wiring.html) | Electrical Engineer |
| [Cost sheet](cost-sheet.md) | Electrical Engineer |

Work in progress and ideas are also tracked as [issues](https://github.com/ajhomem/reindeer-games/issues) and on the [roadmap board](https://github.com/users/ajhomem/projects/2).
