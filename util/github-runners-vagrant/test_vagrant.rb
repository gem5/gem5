#!/usr/bin/env ruby
# Copyright (c) 2026 The Regents of The University of California
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

# Render configuration through a probe DSL; never invoke Vagrant or a guest.
require "fileutils"
require "json"
require "open3"
require "tmpdir"

class ConfigProbe
    attr_reader :provisions, :shares

    def initialize
        @provisions = []
        @shares = []
    end

    def provision(*args, **kwargs)
        @provisions << [args, kwargs]
    end

    def synced_folder(*args, **kwargs)
        @shares << [args, kwargs]
    end

    def method_missing(_name, *_args, **_kwargs, &block)
        block.call(self) if block
        self
    end
end

module Vagrant
    def self.configure(_version)
        yield $probe
    end
end

source = File.read(File.join(__dir__, "Vagrantfile"))
Dir.mktmpdir("vagrant-render-") do |directory|
    source = source.sub("RUNNER_IDS = []", "RUNNER_IDS = [1]")
    source = source.sub('HOSTNAME = "<VM NAME>"', 'HOSTNAME = "loupe"')
    store = File.join(directory, "gem5-protected-resources")
    tools = File.join(directory, "loupe-resource-cache")
    FileUtils.mkdir_p(store)
    FileUtils.mkdir_p(File.join(tools, "control/enrollment"))
    payload = File.join(tools, "control/enrollment/loupe-1.json")
    File.write(payload, "{}", mode: "w", perm: 0600)
    File.write(File.join(tools, "install_guest.py"), "# fixture")
    path = File.join(directory, "Vagrantfile")
    File.write(path, source)
    $probe = ConfigProbe.new
    load(path, true)

    protected = $probe.shares.find do |args, _opts|
        args[1] == "/mnt/gem5-resource-master"
    end
    unless protected && protected[1][:readonly] == true
        raise "Missing host-enforced read-only export"
    end
    private_index = $probe.provisions.index do |args, opts|
        args[0] == "file" && opts[:destination]&.end_with?("/payload.json")
    end
    uploaded = $probe.provisions[private_index][1][:source]
    unless File.realpath(uploaded) == File.realpath(payload)
        raise "Wrong VM enrollment source"
    end
    guard_index = $probe.provisions.index do |_args, opts|
        opts[:inline]&.include?("Drain and stop")
    end
    mkdir_index = $probe.provisions.index do |_args, opts|
        opts[:inline]&.include?("install -d -o vagrant -g vagrant -m 0700")
    end
    unless guard_index < mkdir_index && mkdir_index < private_index
        raise "Private upload must follow the idle gate and private directory"
    end
    uploaded_names = $probe.provisions.map do |args, opts|
        File.basename(opts[:source]) if args[0] == "file"
    end.compact
    premature = %w[action-run.sh runner-cleanup.py] & uploaded_names
    unless premature.empty?
        raise "Generic copies would replace controllers before their backup"
    end
    script_copy = $probe.provisions.find do |_args, opts|
        opts[:inline]&.include?("for file in ")
    end[1][:inline]
    loop_line = script_copy.lines.find { |line| line.include?("for file in ") }
    if loop_line.include?("action-run.sh") ||
       loop_line.include?("runner-cleanup.py")
        raise "Generic install loop replaces controllers before their backup"
    end
    installer = $probe.provisions.find do |_args, opts|
        opts[:inline]&.include?("expected_drain_marker")
    end[1][:inline]
    protected_install_index = $probe.provisions.index do |_args, opts|
        opts[:inline]&.include?("expected_drain_marker")
    end
    service_index = $probe.provisions.index do |_args, opts|
        opts[:inline]&.include?("/home/vagrant/install-runner-service.sh")
    end
    unless protected_install_index < service_index
        raise "Runner service starts before the protected installer succeeds"
    end
    rendered = File.join(directory, "enrollment.sh")
    File.write(rendered, installer)
    raise "Invalid rendered shell" unless system("bash", "-n", rendered)
    python = installer.split("<<'PYTHON'\n", 2)[1].split("\nPYTHON\n", 2)[0]
    _out, error, status = Open3.capture3(
        "python3", "-c", "import ast,sys; ast.parse(sys.stdin.read())",
        stdin_data: python
    )
    raise "Invalid inline Python: #{error}" unless status.success?

    File.chmod(0644, payload)
    begin
        load(path, true)
        raise "Public enrollment accepted"
    rescue RuntimeError => error
        raise unless error.message.include?("require a private enrollment")
    end
    File.unlink(payload)
    begin
        load(path, true)
        raise "Missing enrollment accepted"
    rescue RuntimeError => error
        raise unless error.message.include?("require a private enrollment")
    end
    FileUtils.rmdir(store)
    $probe = ConfigProbe.new
    load(path, true)
    legacy_files = $probe.provisions.map do |args, opts|
        File.basename(opts[:source]) if args[0] == "file"
    end.compact
    unless (%w[action-run.sh runner-cleanup.py] - legacy_files).empty?
        raise "Legacy provisioning lost its controller installation"
    end
end
puts "Protected/legacy Vagrant rendering and provisioning guards passed"
