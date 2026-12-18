## The Stream 

The stream is kinda similar to the ring buffer, but dumber and NOT THREAD SAFE! It has one writer and multiple independent readers that merely holds a "sequence number" in the stream. A writer also holds a sequence number and continuously overwrites old entries in the stream. 

The Stream object is not designed to be thread safe! It is supposed to be used in a monotonic loop where no concurrent write and reads from the stream happen. The stream will continuously overwrite the oldest sample with newer ones regardless of whether the readers have processed them or not.

