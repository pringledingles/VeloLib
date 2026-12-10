# Contributing
PRs welcome. Rules of the road:
1. Every functional change lands with a test in tests/test_main.cpp.
2. Keep the pure core PROS-free — adapters absorb SDK churn.
3. Public API uses inches/degrees; SI conversions live at the edges only.
4. CI must stay green: `cd tests/build && ./test_core` exit 0.
5. Claim accuracy only with numbers and the rig that produced them.
