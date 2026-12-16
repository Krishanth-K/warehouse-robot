# Working M0 (experimental ABox)

The TBox (TLO, NEP, EWHR) is **only** the original in `ontology/`. It is the
source of truth and is byte-identical to commit `8beeaaa` except the `nep`
prefix, which is `<file://nep#>`. No term is added or removed there, and this
folder holds no copy of it.

This folder holds only the experimental M0 the current code runs on, plus a
catalog that points the imports at `../`. Differences from the original M0:
the individuals and facts the code needs (norm involvement, derogation,
dilemma, task), written using original TBox terms only. The 15 terms
once added at tag `ontology-governed-demo` are gone.

Rules:

- The original TBox is not edited.
- M0 may be changed experimentally, using only terms from the original TBox;
  changes become permanent after the professor approves them.
- No new `nep:`, `tlo:` or `ewhr:` terms are invented. What the TBox cannot
  express lives in `config/world_model.yaml`.

`nep:ranks_preferred_norm` has range `nep:EthicalDilemma`, so the M0 states
`Double_Effect_Principle ranks_preferred_norm Urgent_Delivery_Dilemma`. Which
norm the principle prefers is `dilemma_preferred_norm` in the config.

`make ontology` merges the original TBox with this M0 by default. To use the
original M0: `make ontology M0_DIR=$PWD/ontology`.
