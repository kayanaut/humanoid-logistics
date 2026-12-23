# Security policy

Report a security problem privately through GitHub's **Report a vulnerability** button on the repository's Security tab, not in a public issue. A maintainer answers within 14 days and agrees on a disclosure date with you.

## The simulation is built to stay off the network

This project is a simulation for research and evaluation; it does not control a real robot. Its container keeps ROS 2 discovery, gz-transport and the Foxglove bridge on the loopback interface (`127.0.0.1`), so the defaults expose nothing to the network.

A setting that opens one of these interfaces to the network is a security-relevant change. Treat such a change, and any later remote-monitoring work, as in scope for a report.

## Only the latest version on `main` receives fixes

Fixes land on `main` and reach users with the next release. Older releases, from v0.1.0 to v2.0.0, receive no backports; see [docs/releases](docs/releases/).
