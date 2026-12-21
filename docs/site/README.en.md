# CapSule website

The static site lives in this directory and is published at <https://efc-robot.github.io/CapSule/>.

`index.html` has no external build dependency. It switches between Chinese and English, light and dark themes, and the corresponding SOP figures. `assets/videos/` contains cleared showcase clips managed by Git LFS.

`.github/workflows/pages.yml` deploys this directory to GitHub Pages. On first use, a repository administrator must set GitHub Actions as the Pages source.
