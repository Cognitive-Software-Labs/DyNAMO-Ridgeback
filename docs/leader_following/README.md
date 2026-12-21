# Leader following: every document in one place

This folder is the home of the leader-following work. It routes to each page;
the facts live in the pages themselves.

## Start here

**On the web, from any computer:**
<https://cognitive-software-labs.github.io/DyNAMO-Ridgeback/>


- [Documentation site](site/index.html): the whole story in twelve pages,
  with replays of recorded runs, per-run charts and pictures from the
  simulators. Open `site/index.html` in a browser.
- [Results in plain words](site/results.html): does it work, for any reader,
  with a scorecard of the six situations and replays of recorded runs.
- [Words explained](site/glossary.html): every technical word in one
  sentence; the site also explains them on hover.
- Every number in tables: every following run at the end of
  [Results](site/results.html#numbers), the detector and tracker comparisons
  on [Seeing people](site/perception.html#tables) and the recognition
  comparisons on [Knowing who the leader is](site/identity.html#tables), all
  generated from the run files by `tools/leader_follow_results_page`.
- [Progress and next steps](assets/progress.html): the same story on one
  long page.
- [Visual explainer](assets/explainer.html): a plain-language explainer for
  readers outside the project.

## The plan

The plan this work started from is
[`plan/FOLLOWING_leader_in_crowds.md`](plan/FOLLOWING_leader_in_crowds.md):
six phases, each with its check. Its latest handoff is
[`plan/handoffs/FOLLOWING_harder_test_claude.md`](plan/handoffs/FOLLOWING_harder_test_claude.md).
Both live here, not in `docs/plans/`, so every leader-following document is in
this one folder.

## References

- [Architecture](architecture.md): packages, messages, the leader lock, the
  follow controller, the predictor and the metrics.
- [Recognition](recognition.md): how the leader is chosen, remembered and
  recovered.
- [People tracker](people_tracker.md): camera and lidar fusion.
- [Benchmarks](benchmarks.md): the F2 tracking candidates and their scores.
- [Simulation](simulation.md): scenes, routes and ground truth.
- [Environments](environments.md): worlds and people.
- [Remote streaming](remote_streaming.md): measuring how many simulator
  frames a remote browser session really delivers.

## Regenerating the site's data

After new runs, refresh the replays, the per-run charts and the tables,
then commit them with the pages:

```bash
tools/leader_follow_site_data
tools/leader_follow_results_page
```

Both read the run folders under `artifacts/leader-following/`, which are not
in git. After committing, publish the site to GitHub Pages:

```bash
tools/publish_leader_follow_site
```

It copies the committed `site/` and `assets/` folders to the `gh-pages` branch
and pushes it; nothing else from the repository is published.
