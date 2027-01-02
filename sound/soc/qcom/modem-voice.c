// SPDX-License-Identifier: GPL-2.0-only
/*
 * Calls of an external modem on the codec of the SLIMbus.
 *
 * With a Fusion modem such as the MDM9615, the circuit switched calls do not go
 * through the audio DSP of the applications processor: the modem has ports of
 * its own on the SLIMbus and exchanges the sound with the codec. The codec still
 * belongs to the applications processor, that has to power its paths and to open
 * its ports. This is the other end of the codec for that, a PCM without data
 * that runs for the time of a call. Userspace tells the modem to start its side.
 *
 * Copyright (c) 2027, hiru <rlawoehd187@naver.com>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <sound/pcm.h>
#include <sound/soc.h>

struct modem_voice {
	struct wakeup_source *ws;
	unsigned long running;
};

static const struct snd_pcm_hardware modem_voice_hardware = {
	.info			= SNDRV_PCM_INFO_INTERLEAVED,
	.buffer_bytes_max	= 8192,
	.period_bytes_min	= 2048,
	.period_bytes_max	= 4096,
	.periods_min		= 2,
	.periods_max		= 4,
};

static int modem_voice_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	return snd_soc_set_runtime_hwparams(substream, &modem_voice_hardware);
}

static int modem_voice_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	struct modem_voice *voice = snd_soc_component_get_drvdata(component);

	/* The clock of the bus is ours, the call ends without it */
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		set_bit(substream->stream, &voice->running);
		__pm_stay_awake(voice->ws);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		clear_bit(substream->stream, &voice->running);
		if (!voice->running)
			__pm_relax(voice->ws);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static snd_pcm_uframes_t modem_voice_pointer(struct snd_soc_component *component,
					     struct snd_pcm_substream *substream)
{
	return 0;
}

static const struct snd_soc_component_driver modem_voice_component = {
	.name		= "modem-voice",
	.open		= modem_voice_open,
	.trigger	= modem_voice_trigger,
	.pointer	= modem_voice_pointer,
};

static struct snd_soc_dai_driver modem_voice_dai = {
	.name = "modem-voice",
	.playback = {
		.stream_name	= "Modem Voice Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_48000,
		.channels_min	= 1,
		.channels_max	= 1,
	},
	.capture = {
		.stream_name	= "Modem Voice Capture",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_48000,
		.channels_min	= 1,
		.channels_max	= 1,
	},
};

static void modem_voice_unregister_ws(void *ws)
{
	wakeup_source_unregister(ws);
}

static int modem_voice_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct modem_voice *voice;
	int ret;

	voice = devm_kzalloc(dev, sizeof(*voice), GFP_KERNEL);
	if (!voice)
		return -ENOMEM;

	voice->ws = wakeup_source_register(dev, "modem-voice");
	if (!voice->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, modem_voice_unregister_ws, voice->ws);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, voice);

	return devm_snd_soc_register_component(dev, &modem_voice_component,
					       &modem_voice_dai, 1);
}

static const struct of_device_id modem_voice_of_match[] = {
	{ .compatible = "qcom,slim-modem-voice" },
	{}
};
MODULE_DEVICE_TABLE(of, modem_voice_of_match);

static struct platform_driver modem_voice_driver = {
	.probe = modem_voice_probe,
	.driver = {
		.name = "modem-voice",
		.of_match_table = modem_voice_of_match,
	},
};
module_platform_driver(modem_voice_driver);

MODULE_DESCRIPTION("Calls of an external modem on the codec");
MODULE_LICENSE("GPL");
