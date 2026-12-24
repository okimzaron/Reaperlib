# ReaperLib

This repository contains the [Reaper website](https://reaperlib.online/), [documentation](https://reaperlib.online/docs/) and [Lemon-Aid pages](https://reaperlib.online/lemon-aid/). The robot template is maintained separately.

## Find your way around

- Read the [engineering notebook](https://reaperlib.online/notebook/) in `notebook/index.html`.
- Open `index.html` for the homepage and autonomous example.
- Edit `docs/index.html` for the guides. Keep each section ID stable so existing links keep working.
- Check `reaper.js` for navigation and search. Search uses sidebar text and keywords. Add command names to the matching link.
- Check `reaper.css` and `assets/` for styles and shared artwork.

## Before publishing

1. Compare commands with the template headers. Identify features that require newer code.
2. Use action names and configuration files for controls. Refer to routes by purpose and name. Each team chooses its own bindings and route order.
3. Check the section link, search terms and sample code. For example, searching for snap_reset should find Snap Moves.
4. Preview the homepage and documentation on narrow and wide screens.

## Repository history

Claude used to push to github only.
