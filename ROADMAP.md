# Roadmap

The first release focuses on reproducible offline analysis. The next steps are tracked in public issues.

| Priority | Work | Evidence needed |
| --- | --- | --- |
| Hardware review | [Check shutdown routing](https://github.com/alisaadatpour2003-cmd/SetupMotor/issues/1) | Channel map, simulated routing test and supervised review |
| Controller behavior | [Define end-of-trajectory handling](https://github.com/alisaadatpour2003-cmd/SetupMotor/issues/2) | Mocked command history for completion and interruption |
| Reproducibility | [Compare Python and MATLAB results](https://github.com/alisaadatpour2003-cmd/SetupMotor/issues/3) | Shared fixtures and numerical tolerances |

A passing offline check covers fixture analysis only. Hardware changes require separate validation.
