tiltrotor_transition.tex  manuscript v22, IEEE TAES format (IEEEtaes.cls / IEEEtaes.bst V1.1, official AESS template,
                          https://ieee-aess.org/publications/transactions-aes/author-information); compile
                          pdflatex -> bibtex -> pdflatex x2. Previous one-column ieeeconf version: tiltrotor_transition_v18_ieeeconf.tex
IEEE_biblioCONVERTIBLE_verified.bib  every cited entry checked (Crossref / arXiv / publisher), doi + url fields (url is
                          what IEEEtaes.bst prints); the original IEEE_biblioCONVERTIBLE.bib is kept for reference
fig_translational/inner/xz/nominal/adapt.pdf  from sim/make_figs.py (needs sim/results*.npz from sim/sim_tiltrotor.py
                          [--nominal|--noadapt|--grad]); background colors = flight phases
fig_sitl_s1.pdf, fig_sitl_snapshots.pdf  from tiltrotor_px4 (scripts/sitl_figs.py, scripts/sitl_snapshot_fig.py),
                          campaign F2
supplementary.tex         supplementary material (S1 extra simulation signals, S2 admissibility details, S3 SITL implementation,
                          S4 complete SITL campaign, S5 video); cross-references to the paper through xr: build the paper
                          first, then pdflatex/bibtex/pdflatex x2 supplementary. Figures: fig_translational/inner/xz/nominal/
                          adapt.pdf (full versions) and supp/ (SITL figures from tiltrotor_px4, campaign F2)
fig_flight.pdf, fig_xi.pdf, fig_adapt_compact.pdf  compact figures of the paper (sim/make_figs.py, end of the file)
