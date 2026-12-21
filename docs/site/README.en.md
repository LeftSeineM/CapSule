# CapSule website

The static site lives in this directory and is published at <https://leftseinem.github.io/CapSule/> from the personal fork `LeftSeineM/CapSule`.

`index.html` has no external build dependency. It switches between Chinese and English, light and dark themes, and the corresponding SOP figures. `assets/videos/` contains cleared showcase clips managed by Git LFS.

`.github/workflows/pages.yml` deploys this directory to GitHub Pages. GitHub Actions deployment is enabled on the personal fork. `efc-robot/CapSule` keeps the same source for a future organization deployment once a maintainer enables Pages.
