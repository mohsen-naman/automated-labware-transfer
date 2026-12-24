// Labware Transfer recording (T035 step 6): encode raw RGB frames from stdin into an H.264 MP4 with macOS AVFoundation
// (AVAssetWriter). Nothing to install: it uses the system's frameworks, and operator_ui/record.py compiles it with
// swiftc into a scratch folder.
//
//   encode_h264 <out.mp4> <width> <height> <fps> <bit rate, bit/s>   < frames (width*height*3 bytes each, RGB)
//
// Prints "frames N" on success; exits 1 with a reason otherwise.
import AVFoundation
import CoreVideo
import Foundation

let args = CommandLine.arguments
guard args.count == 6, let w = Int(args[2]), let h = Int(args[3]), let fps = Int32(args[4]), let rate = Int(args[5]) else {
    fputs("usage: encode_h264 <out.mp4> <width> <height> <fps> <bit rate>\n", stderr)
    exit(2)
}
let out = URL(fileURLWithPath: args[1])
try? FileManager.default.removeItem(at: out)
let writer: AVAssetWriter
do { writer = try AVAssetWriter(outputURL: out, fileType: .mp4) } catch {
    fputs("cannot write \(out.path): \(error)\n", stderr)
    exit(1)
}
let settings: [String: Any] = [
    AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: w, AVVideoHeightKey: h,
    AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: rate,
                                      AVVideoProfileLevelKey: AVVideoProfileLevelH264MainAutoLevel,
                                      AVVideoMaxKeyFrameIntervalKey: Int(fps) * 2,
                                      AVVideoAllowFrameReorderingKey: false],
]
let input = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
input.expectsMediaDataInRealTime = false
let adaptor = AVAssetWriterInputPixelBufferAdaptor(
    assetWriterInput: input,
    sourcePixelBufferAttributes: [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
                                  kCVPixelBufferWidthKey as String: w, kCVPixelBufferHeightKey as String: h])
writer.add(input)
writer.shouldOptimizeForNetworkUse = true          // the index (moov) first: the page can play while it loads
guard writer.startWriting() else {
    fputs("cannot start: \(String(describing: writer.error))\n", stderr)
    exit(1)
}
writer.startSession(atSourceTime: .zero)

let frameBytes = w * h * 3
let stdin = FileHandle.standardInput
var n: Int64 = 0
func readFrame() -> Data? {
    var data = Data()
    while data.count < frameBytes {
        let chunk = stdin.readData(ofLength: frameBytes - data.count)
        if chunk.isEmpty { return nil }
        data.append(chunk)
    }
    return data
}
while let data = readFrame() {
    while !input.isReadyForMoreMediaData { usleep(1000) }
    var pbOut: CVPixelBuffer?
    CVPixelBufferPoolCreatePixelBuffer(nil, adaptor.pixelBufferPool!, &pbOut)
    guard let pb = pbOut else { fputs("no pixel buffer\n", stderr); exit(1) }
    CVPixelBufferLockBaseAddress(pb, [])
    let base = CVPixelBufferGetBaseAddress(pb)!.assumingMemoryBound(to: UInt8.self)
    let stride = CVPixelBufferGetBytesPerRow(pb)
    data.withUnsafeBytes { (raw: UnsafeRawBufferPointer) in
        let s = raw.bindMemory(to: UInt8.self)
        for y in 0..<h {
            var i = y * w * 3
            var o = y * stride
            for _ in 0..<w {
                base[o] = s[i + 2]; base[o + 1] = s[i + 1]; base[o + 2] = s[i]; base[o + 3] = 255
                i += 3; o += 4
            }
        }
    }
    CVPixelBufferUnlockBaseAddress(pb, [])
    if !adaptor.append(pb, withPresentationTime: CMTime(value: n, timescale: fps)) {
        fputs("append failed at frame \(n): \(String(describing: writer.error))\n", stderr)
        exit(1)
    }
    n += 1
}
input.markAsFinished()
let done = DispatchSemaphore(value: 0)
writer.finishWriting { done.signal() }
done.wait()
if writer.status != .completed {
    fputs("not completed: \(String(describing: writer.error))\n", stderr)
    exit(1)
}
print("frames \(n)")
