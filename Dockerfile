FROM docker.io/osrf/ros:jazzy-desktop-full@sha256:3c8a652de26558a0a734e9f191a56d743fcb2e6c98139587b81f3d1e8888b27c
WORKDIR /ws

RUN apt-get update
RUN apt-get upgrade -y
RUN rosdep update

# install project dependencies
RUN --mount=dst=/ws \
  rosdep install --from-path --ignore-src -y src

CMD ["sleep", "inf"]
