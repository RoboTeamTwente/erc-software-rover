FROM docker.io/osrf/ros:jazzy-desktop-full@sha256:3ac8610dc059107600048762fd1d0b4d46edb3d25dee647f43f1624652207406
WORKDIR /ws

RUN apt-get update
RUN apt-get upgrade -y
RUN rosdep update

# install project dependencies
RUN --mount=dst=/ws \
  rosdep install --from-path --ignore-src -y src

CMD ["sleep", "inf"]
