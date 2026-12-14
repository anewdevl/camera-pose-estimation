# Project Proposal: Camera Pose Estimation from Depth and Point Tracking

**Team:** Adil Mohammed Ul Haq and Ismail Ahmed Ansari

## Overview

We will estimate camera motion from short videos by combining per-frame depth maps with point
tracking. Tracked points are lifted to 3D using depth, and the relative camera pose between frames
is computed as the rigid transform that aligns the two matched 3D point sets. We focus on static
scenes, so all apparent point motion comes from camera motion. Beyond building the pipeline, we
will study which design choices matter (which points to use, how to solve robustly) and diagnose
why the pipeline fails when it does.

## Data

We will record 2 to 3 videos of about 10 seconds each around campus or other static scenes, with
more clips if time allows. Ismail has an iPhone with LiDAR, so we will capture RGB and coarse
metric depth with the Stray Scanner app, following the PromptDA instructions. Because we have
real LiDAR depth, we avoid the monocular scale-alignment problem in the main experiments. As an
optional comparison, we will run Video Depth Anything on the same clips to see how much the
depth source affects pose quality. We already have the devices needed for data collection.

## Approach

1. **Depth.** Use LiDAR depth maps from Stray Scanner (optionally refined with PromptDA).
2. **Point tracking.** Run a point tracker on each video to obtain point correspondences across
   frames. CoTracker3 is our starting candidate, and we will keep other trackers open for
   comparison (like TAPIR or LocoTrack), choosing based on track quality on our clips.
3. **Pose solving.** Back-project tracked points to 3D with depth and solve the relative pose
   between frame pairs as a rigid transform. Poses are chained across the video to produce a
   camera trajectory.

Design questions we will investigate (these are the open questions in the project description):

- **Which points to track and use.** Compare using all tracked points against filtering by tracker
  visibility and confidence, valid depth range, LiDAR confidence, and distance from depth
  discontinuities.
- **How to solve for the transform.** Compare a plain closed-form least-squares solution
  (Kabsch/SVD potentially) against a robust variant (like RANSAC around Kabsch, with a final
  re-fit on the inliers).
- **How to chain poses.** Compare consecutive-pair chaining against keyframe-based chaining, and
  measure drift.

## Evaluation

- Extract relative camera poses from sampled frames using MapAnything, or VGGT, or Pi3, and treat
  them as pseudo ground truth.
- Align our trajectory to the pseudo-GT (similarity alignment) and report absolute trajectory
  error and relative pose error.
- Compare the point-selection, solver and chaining variants above on the same clips.
- **Failure analysis.** When results are poor, determine whether the cause is the point tracks,
  the depth maps, or both, for example by swapping in the other depth source or by measuring
  track quality and depth quality separately.

## Deliverables (main and optional)

- A working pipeline that estimates relative camera poses and a camera trajectory from LiDAR
  depth and tracked points, on our own clips.
- A video demo showing progressive 3D reconstruction by fusing depth maps with the estimated
  poses, with the camera trajectory overlaid on the reconstructed scene.
- A quantitative comparison against pseudo-GT poses (from MapAnything, VGGT, or Pi3), including
  the point-selection, solver and chaining comparisons.
- A failure analysis of whether errors come from the tracks, the depth, or both.
- A final report and presentation.

Optional deliverables (if time allows):

- PromptDA refinement of the LiDAR depth, and its effect on pose accuracy.
- Visualization of the 3D tracks used for pose estimation.
- Comparison of other point trackers against our starting choice.
- A monocular depth baseline (Video Depth Anything) on the same clips, compared against LiDAR.
- ICP refinement of the solved poses, as an extra step after the first solve.

## Existing code and what we will add

We will use existing public models and code: point trackers such as CoTracker3 for tracking (for
now other trackers remain open options), PromptDA and/or Video Depth Anything (depth), and VGGT,
Pi3, or MapAnything (pseudo-GT poses). We will implement the back-projection, the pose solvers
(Kabsch and RANSAC variants), point filtering, trajectory chaining, evaluation metrics, and the
fusion and visualization code. Our contribution is the systematic comparison of design choices
and the failure diagnosis if there are bad qualitative results.

## Resources

We need one GPU with at most 24 GB of memory. We will subsample video frames and limit the number
of tracked points to stay within this budget. No additional data is needed beyond what we record.

## AI tool disclosure

*(This section of the submitted proposal is not reproduced here; see the submitted PDF.)*
