# The ACT version

Before the machine was split into stages, one Action Chunking Transformer did the
whole job: look at the tray, pick a piece, carry it, drop it in a bin.

It worked for a single part, eventually. Teaching it to pick up one gear and drop
it in a box took 200 teleoperated demonstrations, and even then it kept missing
until it planned the whole motion from the first camera frame, because the arm
covers the overhead camera partway through a pick. The problem was what came next. Twenty part
types into twenty bins needed hundreds or thousands more, and when a run failed
there was no way to tell which part of the network had failed, because perception,
grasping and placement all lived in the same weights.

So the job was split into singulation, classification and dropoff, each of which
can be tested on its own. Only the parts that have to generalise do any learning,
and right now none of them do.

The datasets and trained policies from that version are on Hugging Face:

  https://huggingface.co/VEXAutoSort

Trained with [LeRobot](https://github.com/huggingface/lerobot) on an SO-101.
Kept because it is the measurement that justifies the current design, and because
the teleoperation datasets are still useful if the grasp ever needs learning.
