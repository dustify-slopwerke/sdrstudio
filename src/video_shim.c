// Minimal libavcodec/swscale bridge for live DVB video elementary streams.
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/log.h>
#include <libavutil/version.h>
#include <libswscale/swscale.h>
#include <string.h>
#include <stdlib.h>

#if HAVE_AVFILTER
#include <libavfilter/avfilter.h>
#include <libavfilter/buffersrc.h>
#include <libavfilter/buffersink.h>
#endif

typedef struct OutFrame {
    uint8_t *rgba;
    int width, height;
    int64_t pts;
} OutFrame;

typedef struct VideoDecoder {
    const AVCodec *codec;
    AVCodecContext *ctx;
    AVCodecParserContext *parser;
    AVPacket *pkt;
    AVFrame *frame;
    struct SwsContext *sws;
    int sws_w, sws_h, sws_fmt;
    int sws_out_w, sws_out_h;
    // Optional output size requested by the UI (tile pixel size).  Frames
    // are downscaled in swscale before leaving the decoder, avoiding full
    // resolution RGBA copies/upload for small grid tiles.
    int target_w, target_h;
    int64_t last_pts;
#if HAVE_AVFILTER
    // 0 = progressive so far, 2 = deinterlace active, 3 = pass through.
    int deint_mode;
    AVFilterGraph *graph;
    AVFilterContext *src;
    AVFilterContext *sink;
    int graph_w, graph_h, graph_fmt, graph_ok;
    // Input PTS queue used only if the filter output loses its timestamp.
    int64_t *pts_q;
    int pts_head, pts_len, pts_cap;
#endif
    // Queue of decoded frames in presentation order, waiting for the Rust
    // worker to pop them and schedule display against the PTS clock.
    OutFrame *queue;
    int q_head, q_len, q_cap;
    int produced;
} VideoDecoder;

void video_decoder_free(VideoDecoder *d);

static int queue_push(VideoDecoder *d, uint8_t *rgba, int w, int h, int64_t pts) {
    if (d->q_len == d->q_cap) {
        int ncap = d->q_cap ? d->q_cap * 2 : 8;
        OutFrame *nq = (OutFrame *)calloc((size_t)ncap, sizeof(OutFrame));
        if (!nq) return -1;
        for (int i = 0; i < d->q_len; i++) {
            nq[i] = d->queue[(d->q_head + i) % d->q_cap];
        }
        free(d->queue);
        d->queue = nq;
        d->q_cap = ncap;
        d->q_head = 0;
    }
    int idx = (d->q_head + d->q_len) % d->q_cap;
    d->queue[idx].rgba = rgba;
    d->queue[idx].width = w;
    d->queue[idx].height = h;
    d->queue[idx].pts = pts;
    d->q_len++;
    return 0;
}

static int64_t frame_pts(const AVFrame *f, int64_t fallback) {
    int64_t pts = f->best_effort_timestamp;
    if (pts == AV_NOPTS_VALUE) pts = f->pts;
    if (pts == AV_NOPTS_VALUE) pts = fallback;
    return pts;
}

static int frame_is_interlaced(const AVFrame *f) {
#if defined(AV_FRAME_FLAG_INTERLACED)
    return (f->flags & AV_FRAME_FLAG_INTERLACED) != 0;
#else
    return f->interlaced_frame != 0;
#endif
}

// Scale one decoded frame to RGBA and append it to the output queue.
static void emit_rgba(VideoDecoder *d, const AVFrame *frame, int64_t pts) {
    int w = frame->width;
    int h = frame->height;
    int fmt = frame->format;
    if (w <= 0 || h <= 0) return;
    int out_w = w;
    int out_h = h;
    if (d->target_w > 0 && d->target_h > 0 &&
        (long long)d->target_w * d->target_h < (long long)w * h) {
        out_w = d->target_w;
        out_h = d->target_h;
    }
    if (out_w < 2) out_w = 2;
    if (out_h < 2) out_h = 2;
    if (!d->sws || d->sws_w != w || d->sws_h != h || d->sws_fmt != fmt ||
        d->sws_out_w != out_w || d->sws_out_h != out_h) {
        if (d->sws) sws_freeContext(d->sws);
        d->sws = sws_getContext(w, h, fmt, out_w, out_h, AV_PIX_FMT_RGBA,
                                SWS_BILINEAR, NULL, NULL, NULL);
        d->sws_w = w;
        d->sws_h = h;
        d->sws_fmt = fmt;
        d->sws_out_w = out_w;
        d->sws_out_h = out_h;
    }
    if (!d->sws) return;
    uint8_t *rgba = (uint8_t *)malloc((size_t)out_w * (size_t)out_h * 4);
    if (!rgba) return;
    uint8_t *dst[4] = {rgba, NULL, NULL, NULL};
    int strides[4] = {out_w * 4, 0, 0, 0};
    sws_scale(d->sws, (const uint8_t *const *)frame->data,
              frame->linesize, 0, h, dst, strides);
    if (queue_push(d, rgba, out_w, out_h, pts) != 0) {
        free(rgba);
    } else {
        d->produced++;
    }
}

void video_decoder_set_target(VideoDecoder *d, int w, int h) {
    if (!d) return;
    if (w < 0) w = 0;
    if (h < 0) h = 0;
    // Keep output dimensions even for 4:2:0 chroma scaling.
    w &= ~1;
    h &= ~1;
    d->target_w = w;
    d->target_h = h;
}

#if HAVE_AVFILTER

static void ptsq_clear(VideoDecoder *d) {
    d->pts_head = 0;
    d->pts_len = 0;
}

static int64_t ptsq_pop(VideoDecoder *d);

static void ptsq_push(VideoDecoder *d, int64_t pts) {
    // Bound the queue: if the filter ever stops emitting frames (e.g. after
    // an add failure or prolonged stall) old entries must not grow forever.
    if (d->pts_len >= 4096) {
        (void)ptsq_pop(d);
    }
    if (d->pts_len == d->pts_cap) {
        int ncap = d->pts_cap ? d->pts_cap * 2 : 16;
        int64_t *nq = (int64_t *)calloc((size_t)ncap, sizeof(int64_t));
        if (!nq) return;
        for (int i = 0; i < d->pts_len; i++) {
            nq[i] = d->pts_q[(d->pts_head + i) % d->pts_cap];
        }
        free(d->pts_q);
        d->pts_q = nq;
        d->pts_cap = ncap;
        d->pts_head = 0;
    }
    d->pts_q[(d->pts_head + d->pts_len) % d->pts_cap] = pts;
    d->pts_len++;
}

static int64_t ptsq_pop(VideoDecoder *d) {
    if (d->pts_len <= 0) return AV_NOPTS_VALUE;
    int64_t pts = d->pts_q[d->pts_head];
    d->pts_head = (d->pts_head + 1) % d->pts_cap;
    d->pts_len--;
    if (d->pts_len == 0) d->pts_head = 0;
    return pts;
}

static void drain_filter(VideoDecoder *d) {
    if (!d->graph_ok) return;
    AVFrame *out = av_frame_alloc();
    if (!out) return;
    while (av_buffersink_get_frame(d->sink, out) == 0) {
        int64_t queued = ptsq_pop(d);
        emit_rgba(d, out, frame_pts(out, queued != AV_NOPTS_VALUE ? queued : d->last_pts));
        av_frame_unref(out);
    }
    av_frame_free(&out);
}

static int build_deint_graph(VideoDecoder *d, int w, int h, int fmt, const char *name) {
    AVFilterGraph *g = avfilter_graph_alloc();
    if (!g) return 0;
    const AVFilter *buf = avfilter_get_by_name("buffer");
    const AVFilter *bsink = avfilter_get_by_name("buffersink");
    const AVFilter *vf = avfilter_get_by_name(name);
    if (!buf || !bsink || !vf) {
        avfilter_graph_free(&g);
        return 0;
    }
    AVFilterContext *src = NULL;
    AVFilterContext *sink = NULL;
    AVFilterContext *deint = NULL;
    char args[256];
    snprintf(args, sizeof(args),
             "video_size=%dx%d:pix_fmt=%d:time_base=1/90000:pixel_aspect=0/1",
             w, h, fmt);
    if (avfilter_graph_create_filter(&src, buf, "in", args, NULL, g) < 0) goto fail;
    if (avfilter_graph_create_filter(&sink, bsink, "out", NULL, NULL, g) < 0) goto fail;
    if (avfilter_graph_create_filter(&deint, vf, "deint",
                                     "mode=send_frame:parity=auto:deint=interlaced",
                                     NULL, g) < 0) goto fail;
    if (avfilter_link(src, 0, deint, 0) < 0) goto fail;
    if (avfilter_link(deint, 0, sink, 0) < 0) goto fail;
    if (avfilter_graph_config(g, NULL) < 0) goto fail;
    if (d->graph) avfilter_graph_free(&d->graph);
    d->graph = g;
    d->src = src;
    d->sink = sink;
    d->graph_w = w;
    d->graph_h = h;
    d->graph_fmt = fmt;
    d->graph_ok = 1;
    return 1;
fail:
    avfilter_graph_free(&g);
    return 0;
}

static int setup_deint(VideoDecoder *d, int w, int h, int fmt) {
    if (d->graph) {
        avfilter_graph_free(&d->graph);
        d->src = NULL;
        d->sink = NULL;
        d->graph_ok = 0;
    }
    // bwdif is the best-quality deinterlacer; fall back to yadif (or to
    // plain pass-through if neither supports the pixel format).
    if (!build_deint_graph(d, w, h, fmt, "bwdif") &&
        !build_deint_graph(d, w, h, fmt, "yadif")) {
        return 0;
    }
    ptsq_clear(d);
    return 1;
}

#endif

static void drain_frames(VideoDecoder *d) {
    while (avcodec_receive_frame(d->ctx, d->frame) == 0) {
        int w = d->frame->width;
        int h = d->frame->height;
        int fmt = d->frame->format;
        if (w <= 0 || h <= 0) continue;
#if HAVE_AVFILTER
        // deint_mode: 0 = only progressive frames seen so far, 2 = filtering,
        // 3 = filtering unavailable (pass through).  Progressive-only streams
        // pay no filter latency; a later interlaced frame enables it.
        if (d->deint_mode == 0 && frame_is_interlaced(d->frame)) {
            d->deint_mode = 2;
        }
        if (d->deint_mode == 2) {
            if (!d->graph_ok || d->graph_w != w || d->graph_h != h || d->graph_fmt != fmt) {
                if (!setup_deint(d, w, h, fmt)) {
                    // Pixel format or filter unavailable: pass frames through.
                    d->deint_mode = 3;
                }
            }
            if (d->deint_mode == 2) {
                int64_t pts = frame_pts(d->frame, d->last_pts);
                AVFrame *clone = av_frame_clone(d->frame);
                if (clone) {
                    clone->pts = pts;
                    clone->best_effort_timestamp = pts;
                    int rc = av_buffersrc_add_frame_flags(
                        d->src, clone, AV_BUFFERSRC_FLAG_KEEP_REF);
                    av_frame_free(&clone);
                    // Only track PTS for frames the filter actually accepted;
                    // failed adds previously leaked queue entries until the
                    // decoder was recreated on resync/restart.
                    if (rc >= 0) {
                        ptsq_push(d, pts);
                        drain_filter(d);
                    }
                }
                continue;
            }
        }
#endif
        emit_rgba(d, d->frame, frame_pts(d->frame, d->last_pts));
    }
}

VideoDecoder *video_decoder_new(int codec_kind) {
    // Decoder warm-up and transient stream errors would spam the console;
    // keep only fatal FFmpeg diagnostics.
    av_log_set_level(AV_LOG_FATAL);
    enum AVCodecID id = codec_kind == 1 ? AV_CODEC_ID_H264
                      : codec_kind == 2 ? AV_CODEC_ID_MPEG2VIDEO
                      : AV_CODEC_ID_NONE;
    const AVCodec *codec = avcodec_find_decoder(id);
    if (!codec) return NULL;
    VideoDecoder *d = (VideoDecoder *)calloc(1, sizeof(VideoDecoder));
    if (!d) return NULL;
    d->codec = codec;
    d->last_pts = AV_NOPTS_VALUE;
    d->ctx = avcodec_alloc_context3(codec);
    if (!d->ctx) { free(d); return NULL; }
    d->ctx->thread_count = 1;
    // Keep normal reordering enabled so frames come out in presentation
    // order with valid PTS (B-frames need a small reorder delay).
    if (avcodec_open2(d->ctx, codec, NULL) < 0) {
        avcodec_free_context(&d->ctx);
        free(d);
        return NULL;
    }
    d->parser = av_parser_init(codec->id);
    d->pkt = av_packet_alloc();
    d->frame = av_frame_alloc();
    if (!d->parser || !d->pkt || !d->frame) {
        video_decoder_free(d);
        return NULL;
    }
    return d;
}

// Flush buffered codec/parser/filter state and discard queued output frames
// without reallocating the decoder.  Used for a live resync under load so
// catching up does not repeatedly tear down and recreate libavcodec state.
void video_decoder_reset(VideoDecoder *d) {
    if (!d) return;
    if (d->ctx) avcodec_flush_buffers(d->ctx);
    if (d->parser) {
        av_parser_close(d->parser);
        d->parser = av_parser_init(d->codec->id);
    }
    if (d->frame) av_frame_unref(d->frame);
    while (d->q_len > 0) {
        free(d->queue[d->q_head].rgba);
        d->queue[d->q_head].rgba = NULL;
        d->q_head = (d->q_head + 1) % d->q_cap;
        d->q_len--;
    }
    d->q_head = 0;
    d->last_pts = AV_NOPTS_VALUE;
#if HAVE_AVFILTER
    if (d->graph) {
        avfilter_graph_free(&d->graph);
        d->src = NULL;
        d->sink = NULL;
        d->graph_ok = 0;
    }
    d->deint_mode = 0;
    ptsq_clear(d);
#endif
}

void video_decoder_free(VideoDecoder *d) {
    if (!d) return;
#if HAVE_AVFILTER
    if (d->graph) avfilter_graph_free(&d->graph);
    free(d->pts_q);
#endif
    if (d->queue) {
        for (int i = 0; i < d->q_len; i++) {
            free(d->queue[(d->q_head + i) % d->q_cap].rgba);
        }
        free(d->queue);
    }
    if (d->sws) sws_freeContext(d->sws);
    if (d->parser) av_parser_close(d->parser);
    if (d->pkt) av_packet_free(&d->pkt);
    if (d->frame) av_frame_free(&d->frame);
    if (d->ctx) avcodec_free_context(&d->ctx);
    free(d);
}

// Feed Annex-B elementary stream bytes with the PES PTS (90 kHz, or
// AV_NOPTS_VALUE when unavailable).  Returns the number of frames decoded by
// this call; retrieve them in display order with video_decoder_pop().
int video_decoder_feed(VideoDecoder *d, const uint8_t *data, int len, int64_t pts) {
    if (!d || !data || len <= 0) return 0;
    d->produced = 0;
    if (pts != AV_NOPTS_VALUE) d->last_pts = pts;
    uint8_t *buf = (uint8_t *)av_malloc((size_t)len + AV_INPUT_BUFFER_PADDING_SIZE);
    if (!buf) return 0;
    memcpy(buf, data, (size_t)len);
    memset(buf + len, 0, AV_INPUT_BUFFER_PADDING_SIZE);
    int offset = 0;
    int guard = 0;
    int64_t in_pts = pts;
    while (offset < len && guard++ < len + 64) {
        uint8_t *out = NULL;
        int out_size = 0;
        int used = av_parser_parse2(d->parser, d->ctx, &out, &out_size,
                                    buf + offset, len - offset,
                                    in_pts, AV_NOPTS_VALUE, 0);
        if (used < 0) break;
        offset += used;
        in_pts = AV_NOPTS_VALUE;
        if (out_size > 0) {
            av_packet_unref(d->pkt);
            d->pkt->data = out;
            d->pkt->size = out_size;
            d->pkt->pts = d->parser->pts;
            d->pkt->dts = d->parser->dts;
            int r = avcodec_send_packet(d->ctx, d->pkt);
            if (r == 0 || r == AVERROR(EAGAIN)) {
                drain_frames(d);
            }
        }
        // used == 0 with a produced packet means the parser drained a
        // buffered access unit without consuming new bytes; continue with
        // the same input.  Only stop when neither output nor input progress
        // happened.
        if (used == 0 && out_size == 0) break;
    }
    av_free(buf);
    return d->produced;
}

// Peek the oldest decoded frame (valid until video_decoder_pop_done()).
int video_decoder_pop(VideoDecoder *d, const uint8_t **rgba, int *w, int *h, int64_t *pts) {
    if (!d || d->q_len <= 0) return 0;
    OutFrame *f = &d->queue[d->q_head];
    if (rgba) *rgba = f->rgba;
    if (w) *w = f->width;
    if (h) *h = f->height;
    if (pts) *pts = f->pts;
    return 1;
}

void video_decoder_pop_done(VideoDecoder *d) {
    if (!d || d->q_len <= 0) return;
    free(d->queue[d->q_head].rgba);
    d->queue[d->q_head].rgba = NULL;
    d->q_head = (d->q_head + 1) % d->q_cap;
    d->q_len--;
    if (d->q_len == 0) d->q_head = 0;
}
