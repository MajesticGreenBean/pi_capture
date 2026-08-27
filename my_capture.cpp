/**
 * Take a pic with the IMX219 through the v4l2 api, get raw Bayer out.
 *
 * For future me, run:
 * capture   <device>       <num_frames>   <out>       <flags>
 * defaults: "/dev/video0"  1              frame.raw
 *
 * flags:
 *
 *  --subdev    <path>    subdev abs path        (default: /dev/v4l-subdev0)
 *  --pad       <n>       sensor pad             (default: 0)
 *  --size      <WxH>     geometry               (default: 640x480)
 *  --hflip     <0|1>     horizontal flip        (default: 1)
 *  --vflip     <0|1>     vertical flip          (default: 1)
 *
 * TODO: only 10-bit Bayer handled.
 * TODO: iterating /dev/ for the correct subdev node.
 */

#include <cstdint>
#include <cstdlib>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <limits>
#include <linux/media-bus-format.h>
#include <linux/v4l2-controls.h>
#include <sstream>
#include <string>
#include <vector>

#include <fcntl.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <poll.h>
#include <unistd.h>


static inline constexpr char const* DEFAULT_DEV        = "/dev/video0";
static inline constexpr char const* DEFAULT_SUBDEV     = "/dev/v4l-subdev0";
static inline constexpr uint32_t    DEFAULT_SUBDEV_PAD = 0;
static inline constexpr uint32_t    DEFAULT_WIDTH      = 640;
static inline constexpr uint32_t    DEFAULT_HEIGHT     = 480;
static inline constexpr int32_t     DEFAULT_NUM_FRAMES = 1;
// hflip and vflip are ON purely because rpicam test came out BGGR, jus wanna
// keep consistent.
static inline constexpr uint32_t    DEFAULT_HFLIP   = 1;
static inline constexpr uint32_t    DEFAULT_VFLIP   = 1;
static inline constexpr char const* DEFAULT_OUTFILE = "frame.raw";

static inline constexpr int      POLL_TIMEOUT_MS = 2000;
static inline constexpr uint32_t NUM_BUFFERS     = 4;


static char const* get_flag_val(int argc, char** argv, int& argpos, char const* flag) {
    if (argpos + 1 >= argc) {
        std::cout << "[FATAL] Flag " << flag << " needs a value\n";
        std::exit(EXIT_FAILURE);
    }
    return argv[++argpos];
}

static uint32_t parse_u32(char const* val, char const* flag) {
    if (*val == '-' || *val == '+') {
        std::cout << "[FATAL] " << flag << ": expected an unsigned number, got \"" << val << "\"\n";
        std::exit(EXIT_FAILURE);
    }

    char*               end = nullptr;
    unsigned long const v   = std::strtoul(val, &end, 10);
    if (end == val || *end != '\0' || v > std::numeric_limits<uint32_t>::max()) {
        std::cout << "[FATAL] " << flag << ": expected a number, got \"" << val << "\"\n";
        std::exit(EXIT_FAILURE);
    }
    return static_cast<uint32_t>(v);
}

static void parse_size(char const* val, uint32_t& w, uint32_t& h) {
    std::string const argval(val);
    auto const        sep = argval.find('x');
    if (sep == std::string::npos || sep == 0 || sep + 1 == argval.size()) {
        std::cout << "[FATAL] --size: expected WxH, got \"" << argval << "\"\n";
        std::exit(EXIT_FAILURE);
    }

    w = parse_u32(argval.substr(0, sep).c_str(), "--size width");
    h = parse_u32(argval.substr(sep + 1).c_str(), "--size height");

    if (w == 0 || h == 0) {
        std::cout << "FATAL --size: both dimensions must be non-zero, got " << w << 'x' << h << '\n';
        std::exit(EXIT_FAILURE);
    }
}

static uint32_t parse_bool(char const* s, char const* what) {
    uint32_t const v = parse_u32(s, what);
    if (v > 1) {
        std::cout << "FATAL " << what << ": expected 0 or 1, got " << v << '\n';
        std::exit(EXIT_FAILURE);
    }
    return v;
}

/**
 * Just because i use iostream and don't wanna refactor everything to stdio.
 */
static std::string get_hex_string(uint32_t v, int width) {
    std::ostringstream os;
    os << "0x" << std::hex << std::setw(width) << std::setfill('0') << v;
    return os.str();
}

[[noreturn]] static void abort_NOW(char const* what) {
    std::cout << "FATAL " << what << '\n';
    std::exit(EXIT_FAILURE);
}

/**
 * To be honest some of the helpers down here are thanks to this reference:
 * https://docs.kernel.org/userspace-api/media/v4l/capture.c.html.
 */
[[noreturn]] static void handle_posix_abort(char const* fn) {
    std::cout << "FATAL " << fn << ": " << std::strerror(errno) << " (errno " << errno << ")\n";
    std::exit(EXIT_FAILURE);
}

/**
 * syscalls can be interrupted by signals and return -1 with EINTR.
 * Those are apparently for much older systems where lots of weird bugs can
 * happen. Thanks to:
 * https://docs.kernel.org/userspace-api/media/v4l/capture.c.html.
 */
static int xioctl(int fd, unsigned long req, void* arg) {
    int r = 0;
    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

static void set_v4l2_flip(int const sd, uint32_t const id, uint32_t const val, char const* label) {
    v4l2_control ctl{};
    ctl.id    = id;
    ctl.value = static_cast<int32_t>(val);
    if (xioctl(sd, VIDIOC_S_CTRL, &ctl) < 0) {
        handle_posix_abort(label);
    }
    std::cout << label << " = " << ctl.value << '\n';
}

/**
 * Somehow they all have different namespaces...
 * https://github.com/torvalds/linux/blob/master/include/uapi/linux/media-bus-format.h.
 */
static uint32_t get_fourcc_by_mbus10(uint32_t const code) {
    switch (code) {
        case MEDIA_BUS_FMT_SBGGR10_1X10: { return V4L2_PIX_FMT_SBGGR10P; }
        case MEDIA_BUS_FMT_SGBRG10_1X10: { return V4L2_PIX_FMT_SGBRG10P; }
        case MEDIA_BUS_FMT_SGRBG10_1X10: { return V4L2_PIX_FMT_SGRBG10P; }
        case MEDIA_BUS_FMT_SRGGB10_1X10: { return V4L2_PIX_FMT_SRGGB10P; }
        default:                         { return 0; }
    }
}

/**
 * Ascii-ize the uint32_t.
 * For packed Bayer: https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/pixfmt-srggb10p.html.
 * pBAA = BGGR.
 * pRAA = RGGB.
 * pGAA = GBRG.
 * pgAA = GRBG.
 */
static std::string get_fourcc_str(uint32_t f) {
    std::string s(4, '\0');
    s[0] = static_cast<char>(f & 0xFFU);
    s[1] = static_cast<char>((f >> 8) & 0xFFU);
    s[2] = static_cast<char>((f >> 16) & 0xFFU);
    s[3] = static_cast<char>((f >> 24) & 0xFFU);
    return s;
}

struct MappedBuffer_t {
    void*  start  = nullptr;
    size_t length = 0;
};

int main(int argc, char** argv) {
    // ==============================================================================================
    // user arguments stuffs.
    // ==============================================================================================
    std::vector<char const*> positionals;
    char const*              subdev     = DEFAULT_SUBDEV;
    uint32_t                 subdev_pad = DEFAULT_SUBDEV_PAD;
    uint32_t                 width      = DEFAULT_WIDTH;
    uint32_t                 height     = DEFAULT_HEIGHT;
    uint32_t                 hflip      = DEFAULT_HFLIP;
    uint32_t                 vflip      = DEFAULT_VFLIP;

    std::string curr_arg;
    for (int i = 1; i < argc; ++i) {
        curr_arg = argv[i];
        if (curr_arg == "--subdev") {
            subdev = get_flag_val(argc, argv, i, "--subdev");
        } else if (curr_arg == "--pad") {
            subdev_pad = parse_u32(get_flag_val(argc, argv, i, "--pad"), "--pad");
        } else if (curr_arg == "--size") {
            parse_size(get_flag_val(argc, argv, i, "--size"), width, height);
        } else if (curr_arg == "--hflip") {
            hflip = parse_bool(get_flag_val(argc, argv, i, "--hflip"), "--hflip");
        } else if (curr_arg == "--vflip") {
            vflip = parse_bool(get_flag_val(argc, argv, i, "--vflip"), "--vflip");
        } else if (curr_arg.rfind("--", 0) == 0) {
            std::cout << "FATAL unknown option: " << curr_arg << '\n';
            return EXIT_FAILURE;
        } else {
            positionals.push_back(argv[i]);
        }
    }
    std::string device = DEFAULT_DEV;
    if (positionals.size() >= 1) {
        device = positionals[0];
    }
    int32_t num_frames = DEFAULT_NUM_FRAMES;
    if (positionals.size() >= 2) {
        char* end = nullptr;
        long long const parsed = std::strtoll(positionals[1], &end, 10);
        if (end == positionals[1] || *end != '\0' ||
            parsed > std::numeric_limits<int32_t>::max() ||
            parsed < std::numeric_limits<int32_t>::min()) {
            std::cout << "[FATAL] " << "Expected a number at second arg, got \"" << positionals[1] << "\"\n";
            std::exit(EXIT_FAILURE);
        }
        num_frames = static_cast<int32_t>(parsed);
        if (num_frames < 1) {
            std::cout << "[WARN] Got negative for number ofr frames, clamping it to 1\n";
            num_frames = 1;
        }
    }
    std::string outfile = DEFAULT_OUTFILE;
    if (positionals.size() >= 3) {
        outfile = positionals[2];
    }

    // ==============================================================================================
    // open and query capabilties stuff.
    // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/vidioc-querycap.html.
    //
    // Open in both read/write to because we need to ioctl, which write control
    // bits on the device.
    // ==============================================================================================
    int fd = open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        handle_posix_abort("open");
    }
    v4l2_capability cap{};
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
        handle_posix_abort("VIDIOC_QUERYCAP");
    }

    uint32_t caps = cap.capabilities;
    if ((cap.capabilities & V4L2_CAP_DEVICE_CAPS) != 0) {
        caps = cap.device_caps;
    } else {
        std::cout << "[WARN] driver does not report device_caps, fallback to driver-wide capability union, which may be inaccurate.\n";
    }
    std::cout << "driver=" << cap.driver << " card=" << cap.card << " bus=" << cap.bus_info << '\n';
    std::cout << "caps=" << get_hex_string(caps, 8) << " ";
    if ((caps & V4L2_CAP_VIDEO_CAPTURE) != 0) {
        std::cout << "video capture=1 ";
    } else {
        std::cout << "video capture=0 ";
        abort_NOW("node lacks VIDEO_CAPTURE (is it an M-plane node? .fmt.pix_mp)");
    }
    if ((caps & V4L2_CAP_STREAMING) != 0) {
        std::cout << "streaming=1\n";
    } else {
        std::cout << "streaming=0\n";
        abort_NOW("node lacks STREAMING");
    }

    // ==============================================================================================
    // configure the imx and trynna get the bayer ordering.
    // the actual video node is just a bytes receiver and sender.
    // Actual pixel stuffs live on the subdev.
    // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/vidioc-querycap.html.
    // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/subdev-formats.html.
    // ==============================================================================================
    int sd = open(subdev, O_RDWR | O_CLOEXEC);
    if (sd < 0) {
        handle_posix_abort("open subdev");
    }
    set_v4l2_flip(sd, V4L2_CID_HFLIP, hflip, "horizontal_flip");
    set_v4l2_flip(sd, V4L2_CID_VFLIP, vflip, "vertical_flip");
    v4l2_subdev_format subdev_format{};
    subdev_format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
    subdev_format.pad           = subdev_pad;
    subdev_format.format.width  = width;
    subdev_format.format.height = height;
    subdev_format.format.code   = MEDIA_BUS_FMT_SBGGR10_1X10;
    subdev_format.format.field  = V4L2_FIELD_NONE;
    if (xioctl(sd, VIDIOC_SUBDEV_S_FMT, &subdev_format) < 0) {
        handle_posix_abort("VIDIOC_SUBDEV_S_FMT (sensor busy / subdev not found / stale handle?)");
    }

    uint32_t const sd_format_code = subdev_format.format.code;
    uint32_t const sd_fourcc      = get_fourcc_by_mbus10(sd_format_code);
    std::cout << "subdev: (" << subdev_format.format.width << 'x' << subdev_format.format.height << ") ";
    std::cout << "mbus=" << get_hex_string(sd_format_code, 4);

    if (sd_fourcc > 0) {
        std::cout << " (" << get_fourcc_str(sd_fourcc) << ")\n";
    } else {
        std::cout << " (UNKNOWN)\n";
        abort_NOW("subdev mbus code is not a recognizable 10-bit Bayer format");
    }

    if (subdev_format.format.width != width || subdev_format.format.height != height) {
        std::cout << "[WARN] sensor auto snapped to (" << subdev_format.format.width << 'x' << subdev_format.format.height << ")";
        std::cout << " not the specified (" << width << 'x' << height << ").\n";
    }

    // ==============================================================================================
    // Configure the video node to the actual acceptable formats.
    // ==============================================================================================
    v4l2_format vid_format{};
    vid_format.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    vid_format.fmt.pix.width       = subdev_format.format.width;
    vid_format.fmt.pix.height      = subdev_format.format.height;
    vid_format.fmt.pix.pixelformat = sd_fourcc;
    vid_format.fmt.pix.field       = V4L2_FIELD_NONE;
    if (xioctl(fd, VIDIOC_S_FMT, &vid_format) < 0) {
        handle_posix_abort("VIDIO_C_FMT");
    }

    // ==============================================================================================
    // See if all formats we requested are accepted.
    // ==============================================================================================
    if (xioctl(fd, VIDIOC_G_FMT, &vid_format) < 0) {
        handle_posix_abort("VIDIOC_G_FMT");
    }

    uint32_t const stride = vid_format.fmt.pix.bytesperline;
    uint32_t const imgsize = vid_format.fmt.pix.sizeimage;

    std::cout << "negotiated: (" << vid_format.fmt.pix.width << 'x' << vid_format.fmt.pix.height << ") "
              << " fourcc=" << get_fourcc_str(vid_format.fmt.pix.pixelformat)
              << " stride=" << stride << " size=" << imgsize << '\n';

    uint32_t const packed_stride = vid_format.fmt.pix.width * 5U / 4U;
    if (stride != packed_stride) {
        std::cout << "[WARN] stride " << stride << " != unpadded " << packed_stride << ", rows are padded\n";
    }
    if (vid_format.fmt.pix.pixelformat != sd_fourcc) {
        std::cout << "[WARN] video node wants " << get_fourcc_str(vid_format.fmt.pix.pixelformat) << " but sensor wants " << get_fourcc_str(sd_fourcc) << '\n';
    }


    // ==============================================================================================
    // mmap dma stuffs.
    // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/mmap.html.
    // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/dmabuf.html.
    // ==============================================================================================
    v4l2_requestbuffers reqbuf{};
    reqbuf.count  = NUM_BUFFERS;
    reqbuf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    reqbuf.memory = V4L2_MEMORY_MMAP;

    // Allocate.
    if (xioctl(fd, VIDIOC_REQBUFS, &reqbuf) < 0) {
        handle_posix_abort("VIDIOC_REQBUFS");
    }

    std::cout << "REQBUFS granted " << reqbuf.count << " buffers\n";

    // DMA engine needs at least 2 buffers stream frames.
    if (reqbuf.count < 2) {
        abort_NOW("need at least 2 buffers for streaming");
    }

    // MMap.
    std::vector<MappedBuffer_t> bufs(reqbuf.count);
    for (uint32_t i = 0; i < reqbuf.count; ++i) {
        v4l2_buffer b{};
        b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index  = i;
        if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) {
            handle_posix_abort("VIDIOC_QUERYBUF");
        }

        std::cout << "  buf[" << i << "] length=" << b.length << " offset=" << b.m.offset << '\n';

        // https://www.kernel.org/doc/html/v6.12/userspace-api/media/v4l/mmap.html.
        void* ptr = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (ptr == MAP_FAILED) {
            handle_posix_abort("mmap");
        }
        bufs[i].start  = ptr;
        bufs[i].length = b.length;
    }

    // Hand over to dma.
    for (uint32_t i = 0; i < reqbuf.count; ++i) {
        v4l2_buffer b{};
        b.index  = i;
        b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            handle_posix_abort("VIDIOC_QBUF (initial)");
        }
    }

    // ==============================================================================================
    //  Capture, finally.
    // ==============================================================================================
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        handle_posix_abort("VIDIOC_STREAMON");
    }

    {
        v4l2_control ctl{};
        ctl.id = V4L2_CID_EXPOSURE;
        if (xioctl(sd, VIDIOC_G_CTRL, &ctl) == 0) {
            std::cout << "exposure control  : " << ctl.value << '\n';
        } else {
            std::cout << "[WARN] could not read V4L2 exposure control\n";
        }
    }

    struct timespec t0;
    struct timespec t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    for (int i = 0; i < num_frames; ++i) {
        struct pollfd pfd{};
        pfd.fd      = fd;
        pfd.events  = POLLIN;
        pfd.revents = 0;
        int pr = 0;
        do {
            pr = poll(&pfd, 1, POLL_TIMEOUT_MS);
        } while (pr < 0 && errno == EINTR);
        if (pr < 0)  {
            handle_posix_abort("poll");
        }
        if (pr == 0) {
            std::string timeout_in_s = "poll timeout, no frame for " + std::to_string(POLL_TIMEOUT_MS / 1000.0) + "s";
            abort_NOW(timeout_in_s.c_str());
        }

        v4l2_buffer b{};
        b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            handle_posix_abort("VIDIOC_DQBUF");
        }
        if (b.index >= bufs.size()) {
            abort_NOW("DQBUF returned a buffer index outside the pool");
        }

        if (i == 0) {
            std::ofstream out(outfile, std::ios::out | std::ios::binary | std::ios::trunc);
            if (!out) {
                abort_NOW("cannot open output file");
            }
            out.write(reinterpret_cast<char const*>(bufs[b.index].start),
                      static_cast<std::streamsize>(b.bytesused));
            if (!out) {
                abort_NOW("short write to output file");
            }
            std::cout << "frame 0: wrote " << b.bytesused << " bytes to " << outfile << '\n';
        }

        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            handle_posix_abort("VIDIOC_QBUF (recycle)");
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    if (xioctl(fd, VIDIOC_STREAMOFF, &type) < 0) {
        handle_posix_abort("VIDIOC_STREAMOFF");
    }


    // ==============================================================================================
    //  Some neat stats like rpicam.
    // ==============================================================================================
    double const time_taken_in_s = static_cast<double>(t1.tv_sec - t0.tv_sec) + static_cast<double>(t1.tv_nsec - t0.tv_nsec) / 1e9;
    std::cout << std::fixed << std::setprecision(3)
              << "captured " << num_frames << " frames in " << time_taken_in_s << " s = "
              << std::setprecision(2)
              << (static_cast<double>(num_frames) / time_taken_in_s) << " fps\n";

    // ==============================================================================================
    //  Clean up.
    // ==============================================================================================
    for (auto& mb : bufs) {
        munmap(mb.start, mb.length);
    }
    close(sd);
    close(fd);
    return EXIT_SUCCESS;
}
