#!/bin/bash

# Navigate to the workspace root
cd /home/cbarcelo/development/demos || exit 1

echo "🔧 Building Isaac Sim Docker container (if not already built)..."
pixi run isaac-build

echo "🌐 Starting Zenoh router..."
pixi run start_zenoh &
ZENOH_PID=$!

# Give Zenoh a moment to start
sleep 2

echo "📄 Rendering URDF..."
pixi run isaac-render-urdf

echo "🖥️  Allowing Docker to access the host's X11 display (for GUI)..."
xhost +local:root

echo "🐳 Starting Isaac Sim container..."
docker compose -f docker/docker-compose.yaml up --no-deps isaac-sim &

echo "⏳ Waiting 10 seconds for the Isaac Sim container to initialize..."
sleep 10

echo "🤖 Starting host-side ROS 2 bringup..."
pixi run so-arm-isaac &
ROS_PID=$!

echo "✅ All processes started. Press Ctrl+C to stop and clean up."

# Trap Ctrl+C to gracefully kill background processes and spin down the docker container
trap "echo -e '\n🛑 Shutting down processes...'; kill $ROS_PID $ZENOH_PID 2>/dev/null; echo '🐳 Spinning down Isaac Sim Docker container...'; pixi run isaac-down; exit 0" SIGINT SIGTERM

wait