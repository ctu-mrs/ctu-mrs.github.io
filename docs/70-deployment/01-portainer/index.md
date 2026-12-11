---
title: Portainer
pagination_label: Deploying docker using Portainer
description: Deploying docker using Portainer
---

:::warning
This page is describing the upcoming ROS2 version of the MRS UAV System (however, it may be still outdated). If you are looking for ROS1 version of the docs, follow to https://ctu-mrs.github.io/docs/1.5.0/introduction/.
:::

# Deployment using Portainer

[Portainer](https://www.portainer.io/) is a web UI for Docker, it lets you start, stop and edit compose sessions (called stacks) on the drone from your browser, without the need for a terminal.

This page will describe how to run the MRS UAV System as a Portainer stack. For more info about how to start Portainer and connect to it, please check the [prerequisites](https://ctu-mrs.github.io/docs/prerequisites/portainer/).

## Get the mrs_docker repo

Clone the [mrs_docker](https://github.com/ctu-mrs/mrs_docker) repository, then under [deployment/ros2/portainer](https://github.com/ctu-mrs/mrs_docker/tree/master/deployment/ros2/portainer) you'll find:

- `portainer_compose_session` with compose files for starting the Portainer Agent and Server on the drone,
- `mrs_uav_system_stack/gnss_stack` with the `compose.yaml` and `stack.env` of an example stack,
- `mrs_uav_system_stack/gnss_shared_data` for packing the shared data (configs, etc.) into an image,
- `colcon_workspace_builder` for building your own packages into an image.

## Prepare the images

Portainer has no access to the files on your computer, so the shared data are packed into the `shared_data_gnss` image, which the `copy_shared_data` service copies into a volume when the stack starts. Edit the files in `gnss_shared_data/shared_data` and run:

```bash
./build_image.sh
```

The image is exported to `~/docker/shared_data_gnss.tar.gz`, upload it to the drone in Portainer under **Images > Import**. The same applies to the [ctumrs/mrs_uav_system](https://hub.docker.com/r/ctumrs/mrs_uav_system) image if the drone has no internet access.

## Configure environment variables

Environment variables are set _by hand_ in Portainer for every stack, Portainer then writes them to `stack.env` which is passed to every service. You can use the **Load variables from .env file** button to load the provided `gnss_stack/stack.env` as a starting point.

For more info about setting the environment variables, check the [native installation](https://ctu-mrs.github.io/docs/deployment/native/bashrc_configuration#bashrc-for-a-real-uav).

The `zenoh` service only starts the Zenoh router when `RMW_IMPLEMENTATION` is set to `rmw_zenoh_cpp`, otherwise it exits right away.

## Deploy the stack

1. Open Portainer and select the environment of your drone.
2. Go to **Stacks > Add stack** and give it a name.
3. Paste `gnss_stack/compose.yaml` into the **Web editor**, editing it according to your needs, for example to add or remove sensors your drone uses.
4. Set the environment variables as described above.
5. Click **Deploy the stack**.

The stack can be stopped, started and edited from its page, where you can also see the logs of each container.

### Useful info

The `copy_shared_data` container will exit after it copies the shared data, this is expected, the ROS services wait for it to finish before they start.

Every time you change the shared data, you need to rebuild and re-upload the `shared_data_gnss` image and then redeploy the stack.
