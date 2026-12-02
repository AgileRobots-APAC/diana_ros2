FROM ros:jazzy-ros-base

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy \
    RCUTILS_COLORIZED_OUTPUT=1

ENV CXXFLAGS=-DEIGEN_MPL2_ONLY

ARG USER_UID=1001
ARG USER_GID=1001
ARG USERNAME=user

# Optionally use the TUNA Ubuntu mirror.
ARG USE_TUNA_MIRROR=false

RUN if [ "$USE_TUNA_MIRROR" = "true" ]; then \
        find /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) \
          -exec sed -i \
            -e 's|http://archive.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
            -e 's|http://security.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
            {} + \
        && printf '%s\n' \
          'Acquire::http::Proxy::mirrors.tuna.tsinghua.edu.cn "DIRECT";' \
          'Acquire::https::Proxy::mirrors.tuna.tsinghua.edu.cn "DIRECT";' \
          'Acquire::Retries "3";' \
          > /etc/apt/apt.conf.d/99diana-download; \
    fi

# Optionally use the TUNA ROS 2 mirror.
RUN if [ "$USE_TUNA_MIRROR" = "true" ]; then \
        find -L /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) \
          -exec sed -i \
            -e 's|http://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
            -e 's|https://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
            {} +; \
    fi
    
# Disable source-package indexes for the TUNA ROS 2 mirror.
RUN if [ "$USE_TUNA_MIRROR" = "true" ]; then \
        for file in /etc/apt/sources.list.d/*.sources \
                    /etc/apt/sources.list.d/*.list; do \
            if [ -f "$file" ] && \
               grep -q 'mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu' "$file"; then \
                sed -i \
                    -e 's/^Types:.*/Types: deb/' \
                    -e '/^[[:space:]]*deb-src[[:space:]]/s/^/# /' \
                    "$file"; \
            fi; \
        done; \
    fi
    
    
    
# Install essential packages and ROS development tools
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    bash-completion \
    curl \
    gdb \
    git \
    nano \
    iputils-ping \
    openssh-client \
    python3-colcon-argcomplete \
    python3-colcon-common-extensions \
    sudo \
    vim \
    libgtest-dev \
    libgmock-dev \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# Setup user configuration
RUN if getent passwd $USER_UID > /dev/null; then \
    userdel "$(getent passwd $USER_UID | cut -d: -f1)"; \
    fi \
    && if ! getent group $USER_GID > /dev/null; then \
    groupadd --gid $USER_GID $USERNAME; \
    fi \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers \
    && echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/$USERNAME/.bashrc




USER $USERNAME

# Install some ROS 2 dependencies to create a cache layer
RUN sudo apt-get update \
    && sudo apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-sdformat-urdf \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-ros2controlcli \
    ros-jazzy-controller-interface \
    ros-jazzy-hardware-interface-testing \
    ros-jazzy-ament-cmake-clang-format \
    ros-jazzy-ament-cmake-clang-tidy \
    ros-jazzy-controller-manager \
    ros-jazzy-ros2-control-test-assets \
    ros-jazzy-gz-sim-vendor \
    ros-jazzy-gz-plugin-vendor \
    ros-jazzy-hardware-interface \
    ros-jazzy-control-msgs \
    ros-jazzy-backward-ros \
    ros-jazzy-generate-parameter-library \
    ros-jazzy-realtime-tools \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-broadcaster \
    ros-jazzy-moveit-ros-move-group \
    ros-jazzy-moveit-kinematics \
    ros-jazzy-moveit-planners-ompl \
    ros-jazzy-moveit-ros-visualization \
    ros-jazzy-joint-trajectory-controller \
    ros-jazzy-moveit-simple-controller-manager \
    ros-jazzy-rviz2 \
    ros-jazzy-xacro \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-joy \
    ros-jazzy-teleop-twist-joy \
    && sudo apt-get clean \
    && sudo rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

COPY . /ros2_ws/src
RUN sudo chown -R $USER_UID:$USER_GID /ros2_ws \
    && vcs import src < src/dependency.repos --recursive --skip-existing \
    && sudo apt-get update \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y \
    && sudo apt-get clean \
    && sudo rm -rf /var/lib/apt/lists/* \
    && rm -rf /home/$USERNAME/.ros \
    && rm -rf src \
    && mkdir -p src

COPY ./diana_entrypoint.sh /diana_entrypoint.sh
RUN sudo chmod +x /diana_entrypoint.sh

# Set the default shell to bash and the workdir to the source directory
SHELL [ "/bin/bash", "-c" ]
ENTRYPOINT [ "/diana_entrypoint.sh" ]
CMD [ "/bin/bash" ]
WORKDIR /ros2_ws
